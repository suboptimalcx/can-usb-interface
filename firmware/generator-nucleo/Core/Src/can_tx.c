/**
 * can_tx.c - the CAN side of the generator (send only).
 *
 * can_tx_send() -> FDCAN hardware TX FIFO (3 frames) -> bus.
 * No interrupts: everything here is called from the main loop.
 */
#include "can_tx.h"
#include "fdcan.h"

/* ---- Bit timing tables (FDCAN clock = 80 MHz), same values as the reader PCB ----
 * Bit time = presc x (1 + seg1 + seg2) clock periods. Sample point 80 %.
 * Only the entries marked 'ok' are supported; the rest answer UNSUPPORTED. */
typedef struct {
    bool     ok;
    uint16_t presc;
    uint16_t seg1;
    uint8_t  seg2;
    uint8_t  sjw;
    uint8_t  tdc_offset;   /* data phase only: TX delay compensation, 0 = off */
} bit_timing_t;

#define NUM_S_CODES 9u     /* S0..S8 */
#define NUM_Y_CODES 10u    /* Y0..Y9 */

static const bit_timing_t nominal_timing[NUM_S_CODES] = {
    [6] = { true, 1u, 127u, 32u, 32u, 0u },    /* S6: 500 kbit/s = 80 MHz / 160 */
};
static const bit_timing_t data_timing[NUM_Y_CODES] = {
    [2] = { true, 1u, 31u, 8u, 8u, 31u },      /* Y2: 2 Mbit/s = 80 MHz / 40, TDC at sample point */
};

/* ---- Per-channel state ---- */
typedef struct {
    uint8_t   s_code;      /* nominal bit rate (S code)                      */
    uint8_t   y_code;      /* data bit rate (Y code)                         */
    bool      silent;      /* M1: listen only                                */
    bool      auto_retx;   /* A1: automatic retransmission                   */
    bool      open;
    uint32_t  tx_full;     /* sends rejected because the TX FIFO was full    */
    bus_lec_t last_lec;    /* hardware resets LEC when read, so keep it here */
} channel_t;

static FDCAN_HandleTypeDef *const ch_handle[CAN_TX_NUM_CH] = { &hfdcan1, &hfdcan2 };
static channel_t                  chan[CAN_TX_NUM_CH];

void can_tx_init(void)
{
    for (uint8_t ch = 0u; ch < CAN_TX_NUM_CH; ch++) {
        chan[ch].s_code    = 6u;      /* power-up state (protocol.md section 4) */
        chan[ch].y_code    = 2u;
        chan[ch].silent    = false;
        chan[ch].auto_retx = true;
        chan[ch].open      = false;
        chan[ch].tx_full   = 0u;
        chan[ch].last_lec  = LEC_NONE;
    }
}

/* ======================================================================= */
/* Settings                                                                */
/* ======================================================================= */

/* Common checks for all settings: valid channel, and channel closed. */
static can_tx_result_t check_closed(uint8_t ch)
{
    if (ch >= CAN_TX_NUM_CH) { return CAN_TX_ERR_BAD_CH; }
    if (chan[ch].open)       { return CAN_TX_ERR_OPEN; }
    return CAN_TX_OK;
}

can_tx_result_t can_tx_set_bitrate(uint8_t ch, uint8_t code)
{
    const can_tx_result_t r = check_closed(ch);
    if (r != CAN_TX_OK) { return r; }
    if ((code >= NUM_S_CODES) || !nominal_timing[code].ok) { return CAN_TX_ERR_UNSUPPORTED; }
    chan[ch].s_code = code;
    return CAN_TX_OK;
}

can_tx_result_t can_tx_set_data_bitrate(uint8_t ch, uint8_t code)
{
    const can_tx_result_t r = check_closed(ch);
    if (r != CAN_TX_OK) { return r; }
    if ((code >= NUM_Y_CODES) || !data_timing[code].ok) { return CAN_TX_ERR_UNSUPPORTED; }
    chan[ch].y_code = code;
    return CAN_TX_OK;
}

can_tx_result_t can_tx_set_silent(uint8_t ch, bool silent)
{
    const can_tx_result_t r = check_closed(ch);
    if (r != CAN_TX_OK) { return r; }
    chan[ch].silent = silent;
    return CAN_TX_OK;
}

can_tx_result_t can_tx_set_auto_retx(uint8_t ch, bool on)
{
    const can_tx_result_t r = check_closed(ch);
    if (r != CAN_TX_OK) { return r; }
    chan[ch].auto_retx = on;
    return CAN_TX_OK;
}

/* ======================================================================= */
/* Open / close                                                            */
/* ======================================================================= */

/* Apply the channel's settings and start it. HAL_FDCAN_Init() may be called
 * again while the FDCAN is stopped (HAL state READY). All config calls must
 * come before Start. */
static bool channel_start(uint8_t ch)
{
    FDCAN_HandleTypeDef *const h  = ch_handle[ch];
    const bit_timing_t *const  nt = &nominal_timing[chan[ch].s_code];
    const bit_timing_t *const  dt = &data_timing[chan[ch].y_code];

    h->Init.Mode                 = chan[ch].silent ? FDCAN_MODE_BUS_MONITORING : FDCAN_MODE_NORMAL;
    h->Init.AutoRetransmission   = chan[ch].auto_retx ? ENABLE : DISABLE;
    h->Init.NominalPrescaler     = nt->presc;
    h->Init.NominalTimeSeg1      = nt->seg1;
    h->Init.NominalTimeSeg2      = nt->seg2;
    h->Init.NominalSyncJumpWidth = nt->sjw;
    h->Init.DataPrescaler        = dt->presc;
    h->Init.DataTimeSeg1         = dt->seg1;
    h->Init.DataTimeSeg2         = dt->seg2;
    h->Init.DataSyncJumpWidth    = dt->sjw;
    if (HAL_FDCAN_Init(h) != HAL_OK) {
        return false;
    }

    /* Reject every received frame: the generator only sends. The hardware
     * still ACKs frames, because the ACK does not depend on the filters. */
    if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }
    /* TX delay compensation: needed to SEND CAN FD with a data phase above 1 Mbit/s. */
    if (dt->tdc_offset != 0u) {
        if ((HAL_FDCAN_ConfigTxDelayCompensation(h, dt->tdc_offset, 0u) != HAL_OK) ||
            (HAL_FDCAN_EnableTxDelayCompensation(h) != HAL_OK)) {
            return false;
        }
    } else if (HAL_FDCAN_DisableTxDelayCompensation(h) != HAL_OK) {
        return false;
    }
    return (HAL_FDCAN_Start(h) == HAL_OK);
}

can_tx_result_t can_tx_open(uint8_t ch)
{
    const can_tx_result_t r = check_closed(ch);
    if (r != CAN_TX_OK) { return r; }
    if (!channel_start(ch)) {
        return CAN_TX_ERR_HW;
    }
    chan[ch].last_lec = LEC_NONE;
    chan[ch].open     = true;
    return CAN_TX_OK;
}

can_tx_result_t can_tx_close(uint8_t ch)
{
    if (ch >= CAN_TX_NUM_CH) { return CAN_TX_ERR_BAD_CH; }
    if (chan[ch].open) {
        (void)HAL_FDCAN_Stop(ch_handle[ch]);   /* also works after bus-off */
        chan[ch].open = false;
    }
    return CAN_TX_OK;                          /* closing a closed channel is fine */
}

/* ======================================================================= */
/* Send                                                                    */
/* ======================================================================= */

can_tx_result_t can_tx_check_ready(uint8_t ch)
{
    if (ch >= CAN_TX_NUM_CH) { return CAN_TX_ERR_BAD_CH; }
    if (!chan[ch].open)      { return CAN_TX_ERR_CLOSED; }
    if (chan[ch].silent)     { return CAN_TX_ERR_SILENT; }
    return CAN_TX_OK;
}

can_tx_result_t can_tx_send(uint8_t ch, const frame_t *f)
{
    const can_tx_result_t r = can_tx_check_ready(ch);
    if (r != CAN_TX_OK) { return r; }

    FDCAN_HandleTypeDef *const h = ch_handle[ch];
    if (HAL_FDCAN_GetTxFifoFreeLevel(h) == 0u) {
        chan[ch].tx_full++;
        return CAN_TX_ERR_TX_FULL;
    }

    FDCAN_TxHeaderTypeDef hdr;
    hdr.Identifier          = f->id;
    hdr.IdType              = ((f->flags & FRAME_FLAG_EXT) != 0u) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    hdr.TxFrameType         = ((f->flags & FRAME_FLAG_RTR) != 0u) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    hdr.DataLength          = frame_len_to_dlc(f->len);   /* this HAL uses the plain DLC 0..15 */
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = ((f->flags & FRAME_FLAG_BRS) != 0u) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    hdr.FDFormat            = ((f->flags & FRAME_FLAG_FD) != 0u) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0u;

    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &hdr, f->data) != HAL_OK) {
        return CAN_TX_ERR_HW;
    }
    return CAN_TX_OK;
}

uint32_t can_tx_full_count(uint8_t ch)
{
    return (ch < CAN_TX_NUM_CH) ? chan[ch].tx_full : 0u;
}

/* ======================================================================= */
/* TX FIFO level (for the generator)                                       */
/* ======================================================================= */

uint32_t can_tx_free(uint8_t ch)
{
    if ((ch >= CAN_TX_NUM_CH) || !chan[ch].open) {
        return 0u;
    }
    return HAL_FDCAN_GetTxFifoFreeLevel(ch_handle[ch]);
}

/* Each TX buffer has one bit: first in TXBAR (send request just written), then
 * in TXBRP (request pending) until the frame was sent. TXBAR is read first, so
 * a request that moves from one to the other in between is not missed. */
uint32_t can_tx_pending(uint8_t ch)
{
    if ((ch >= CAN_TX_NUM_CH) || !chan[ch].open) {
        return 0u;
    }
    const FDCAN_GlobalTypeDef *const fd = ch_handle[ch]->Instance;
    const uint32_t requested = fd->TXBAR;
    const uint32_t waiting   = fd->TXBRP;
    return (uint32_t)__builtin_popcount((requested | waiting) & FDCAN_TXBRP_TRP);
}

/* Empties the TX FIFO by restarting the channel. The FDCAN can also cancel
 * single frames, but this is not intended for FIFO mode. Setting INIT takes the
 * channel off the bus, so the number read after it is final. The error counters
 * are kept. If the restart fails, the channel is closed afterwards. */
uint32_t can_tx_drop_pending(uint8_t ch)
{
    if ((ch >= CAN_TX_NUM_CH) || !chan[ch].open) {
        return 0u;
    }
    FDCAN_HandleTypeDef *const h     = ch_handle[ch];
    const uint32_t             start = HAL_GetTick();

    SET_BIT(h->Instance->CCCR, FDCAN_CCCR_INIT);
    while (((h->Instance->CCCR & FDCAN_CCCR_INIT) == 0u) && ((HAL_GetTick() - start) <= 2u)) {
    }
    const uint32_t dropped = can_tx_pending(ch);

    if ((HAL_FDCAN_Stop(h) != HAL_OK) || !channel_start(ch)) {
        chan[ch].open = false;
    }
    return dropped;
}

/* ======================================================================= */
/* Bus status                                                              */
/* ======================================================================= */

void can_tx_get_bus_status(uint8_t ch, bus_status_t *st)
{
    st->state = BUS_CLOSED;
    st->tec   = 0u;
    st->rec   = 0u;
    st->lec   = LEC_NONE;
    if (ch >= CAN_TX_NUM_CH) {
        return;
    }

    FDCAN_HandleTypeDef *const h = ch_handle[ch];
    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef  ec;
    (void)HAL_FDCAN_GetProtocolStatus(h, &ps);   /* reading resets LEC/DLEC to "no change" */
    (void)HAL_FDCAN_GetErrorCounters(h, &ec);

    /* Last error: 7 = "no change since last read" -> keep the previous one.
     * An error in the fast data phase of an FD frame is reported in DLEC. */
    if (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
        chan[ch].last_lec = (bus_lec_t)ps.LastErrorCode;
    }
    if ((ps.DataLastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) &&
        (ps.DataLastErrorCode != FDCAN_PROTOCOL_ERROR_NONE)) {
        chan[ch].last_lec = (bus_lec_t)ps.DataLastErrorCode;
    }

    st->tec = (uint8_t)ec.TxErrorCnt;
    st->rec = (uint8_t)ec.RxErrorCnt;
    st->lec = chan[ch].last_lec;

    if (!chan[ch].open)             { st->state = BUS_CLOSED;  }
    else if (ps.BusOff != 0u)       { st->state = BUS_OFF;     }
    else if (ps.ErrorPassive != 0u) { st->state = BUS_PASSIVE; }
    else if (ps.Warning != 0u)      { st->state = BUS_WARNING; }
    else                            { st->state = BUS_ACTIVE;  }
}

/* Bus-off: the FDCAN has switched itself off by setting CCCR.INIT, and stays
 * off until software clears it. After clearing, the hardware waits until the
 * bus was quiet for 128 x 11 recessive bits (~3 ms at 500k), then rejoins with
 * TEC = REC = 0. The HAL has no function for this. Only CCCR is checked (not
 * PSR): reading PSR would reset the last error code. */
void can_tx_recover(uint8_t ch)
{
    if ((ch >= CAN_TX_NUM_CH) || !chan[ch].open) {
        return;
    }
    FDCAN_GlobalTypeDef *const fd = ch_handle[ch]->Instance;
    if ((fd->CCCR & FDCAN_CCCR_INIT) != 0u) {
        CLEAR_BIT(fd->CCCR, FDCAN_CCCR_INIT);
    }
}
