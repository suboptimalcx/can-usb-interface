/**
 * can_if.c - the two CAN channels.
 *
 * Receive path:
 *   frame on the bus -> FDCAN hardware RX FIFO0 (only 3 frames!) -> interrupt
 *   -> HAL_FDCAN_RxFifo0Callback() copies it + timestamp into this channel's
 *   ring buffer -> the main loop takes it out with can_if_read().
 *
 * Send path (main loop only):
 *   can_if_send() -> FDCAN hardware TX FIFO (3 frames) -> bus.
 */
#include "can_if.h"
#include "fdcan.h"
#include "ringbuf.h"
#include "timebase.h"

/* ---- Bit timing tables (FDCAN clock = 80 MHz) ----
 * Bit time = presc x (1 + seg1 + seg2) clock periods. Sample point 80 %.
 * Only the entries marked 'ok' are supported; the rest answer UNSUPPORTED.
 * More can be added later (e.g. S5 = 250k: presc 2, same seg1/seg2/sjw). */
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

static FDCAN_HandleTypeDef *const ch_handle[CAN_IF_NUM_CH] = { &hfdcan1, &hfdcan2 };

static channel_t         chan[CAN_IF_NUM_CH];
static ringbuf_t         rx_buf[CAN_IF_NUM_CH];      /* one per channel: one writer, one reader */
static volatile uint32_t hw_fifo_lost[CAN_IF_NUM_CH];

void can_if_init(void)
{
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        chan[ch].s_code    = 6u;      /* power-up state (protocol.md section 4) */
        chan[ch].y_code    = 2u;
        chan[ch].silent    = false;
        chan[ch].auto_retx = true;
        chan[ch].open      = false;
        chan[ch].last_lec  = LEC_NONE;
    }
}

/* ======================================================================= */
/* Settings                                                                */
/* ======================================================================= */

/* Common checks for all settings: valid channel, and channel closed. */
static can_if_result_t check_closed(uint8_t ch)
{
    if (ch >= CAN_IF_NUM_CH) { return CAN_IF_ERR_BAD_CH; }
    if (chan[ch].open)       { return CAN_IF_ERR_OPEN; }
    return CAN_IF_OK;
}

can_if_result_t can_if_set_bitrate(uint8_t ch, uint8_t code)
{
    const can_if_result_t r = check_closed(ch);
    if (r != CAN_IF_OK) { return r; }
    if ((code >= NUM_S_CODES) || !nominal_timing[code].ok) { return CAN_IF_ERR_UNSUPPORTED; }
    chan[ch].s_code = code;
    return CAN_IF_OK;
}

can_if_result_t can_if_set_data_bitrate(uint8_t ch, uint8_t code)
{
    const can_if_result_t r = check_closed(ch);
    if (r != CAN_IF_OK) { return r; }
    if ((code >= NUM_Y_CODES) || !data_timing[code].ok) { return CAN_IF_ERR_UNSUPPORTED; }
    chan[ch].y_code = code;
    return CAN_IF_OK;
}

can_if_result_t can_if_set_silent(uint8_t ch, bool silent)
{
    const can_if_result_t r = check_closed(ch);
    if (r != CAN_IF_OK) { return r; }
    chan[ch].silent = silent;
    return CAN_IF_OK;
}

can_if_result_t can_if_set_auto_retx(uint8_t ch, bool on)
{
    const can_if_result_t r = check_closed(ch);
    if (r != CAN_IF_OK) { return r; }
    chan[ch].auto_retx = on;
    return CAN_IF_OK;
}

/* ======================================================================= */
/* Open / close                                                            */
/* ======================================================================= */

/* Apply the channel's settings and start it. HAL_FDCAN_Init() may be called
 * again while the FDCAN is stopped (HAL state READY): it re-enters init mode
 * and writes the new timing/mode. All config calls must come before Start. */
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

    /* Accept every standard and extended frame (also remote frames) into RX FIFO0. */
    if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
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
    /* Hardware timestamp: at the start of every frame, the FDCAN copies the
     * TIM3 counter (1 MHz) into the frame. The internal counter is not used
     * because it counts CAN bit times, which change length in CAN FD's fast
     * data phase. */
    if (HAL_FDCAN_EnableTimestampCounter(h, FDCAN_TIMESTAMP_EXTERNAL) != HAL_OK) {
        return false;
    }
    /* Interrupt when a new frame arrives, and when the hardware FIFO overflowed. */
    if (HAL_FDCAN_ActivateNotification(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                          FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0u) != HAL_OK) {
        return false;
    }
    return (HAL_FDCAN_Start(h) == HAL_OK);
}

can_if_result_t can_if_open(uint8_t ch)
{
    const can_if_result_t r = check_closed(ch);
    if (r != CAN_IF_OK) { return r; }
    if (!channel_start(ch)) {
        return CAN_IF_ERR_HW;
    }
    chan[ch].last_lec = LEC_NONE;
    chan[ch].open     = true;
    return CAN_IF_OK;
}

can_if_result_t can_if_close(uint8_t ch)
{
    if (ch >= CAN_IF_NUM_CH) { return CAN_IF_ERR_BAD_CH; }
    if (chan[ch].open) {
        (void)HAL_FDCAN_Stop(ch_handle[ch]);   /* also works after bus-off */
        chan[ch].open = false;
    }
    return CAN_IF_OK;                          /* closing a closed channel is fine */
}

/* ======================================================================= */
/* Send                                                                    */
/* ======================================================================= */

can_if_result_t can_if_send(uint8_t ch, const frame_t *f)
{
    if (ch >= CAN_IF_NUM_CH) { return CAN_IF_ERR_BAD_CH; }
    if (!chan[ch].open)      { return CAN_IF_ERR_CLOSED; }
    if (chan[ch].silent)     { return CAN_IF_ERR_SILENT; }

    FDCAN_HandleTypeDef *const h = ch_handle[ch];
    if (HAL_FDCAN_GetTxFifoFreeLevel(h) == 0u) {
        chan[ch].tx_full++;
        return CAN_IF_ERR_TX_FULL;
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
        return CAN_IF_ERR_HW;
    }
    return CAN_IF_OK;
}

/* ======================================================================= */
/* Bus status                                                              */
/* ======================================================================= */

void can_if_get_bus_status(uint8_t ch, bus_status_t *st)
{
    st->state = BUS_CLOSED;
    st->tec   = 0u;
    st->rec   = 0u;
    st->lec   = LEC_NONE;
    if (ch >= CAN_IF_NUM_CH) {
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

    if (!chan[ch].open)            { st->state = BUS_CLOSED;  }
    else if (ps.BusOff != 0u)      { st->state = BUS_OFF;     }
    else if (ps.ErrorPassive != 0u){ st->state = BUS_PASSIVE; }
    else if (ps.Warning != 0u)     { st->state = BUS_WARNING; }
    else                           { st->state = BUS_ACTIVE;  }
}

/* Bus-off: the FDCAN has switched itself off by setting CCCR.INIT, and stays
 * off until software clears it. After clearing, the hardware waits until the
 * bus was quiet for 128 x 11 recessive bits (~3 ms at 500k), then rejoins as
 * error-active with TEC = REC = 0. Frames still in the TX FIFO are sent then.
 * The HAL has no function for this, so the bit is cleared directly.
 * Only CCCR is checked (not PSR): reading PSR would reset the last error code. */
void can_if_recover(uint8_t ch)
{
    if ((ch >= CAN_IF_NUM_CH) || !chan[ch].open) {
        return;
    }
    FDCAN_GlobalTypeDef *const fd = ch_handle[ch]->Instance;
    if ((fd->CCCR & FDCAN_CCCR_INIT) != 0u) {
        CLEAR_BIT(fd->CCCR, FDCAN_CCCR_INIT);
    }
}

/* ======================================================================= */
/* Receive                                                                 */
/* ======================================================================= */

bool can_if_read(uint8_t ch, frame_t *out)
{
    return (ch < CAN_IF_NUM_CH) && ringbuf_pop(&rx_buf[ch], out);
}

uint32_t can_if_rx_dropped(uint8_t ch)
{
    return (ch < CAN_IF_NUM_CH) ? rx_buf[ch].dropped : 0u;
}

uint32_t can_if_hw_fifo_lost(uint8_t ch)
{
    return (ch < CAN_IF_NUM_CH) ? hw_fifo_lost[ch] : 0u;
}

uint32_t can_if_tx_full(uint8_t ch)
{
    return (ch < CAN_IF_NUM_CH) ? chan[ch].tx_full : 0u;
}

/* Called by the HAL from the FDCAN1_IT0 / FDCAN2_IT0 interrupt. */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    const uint8_t ch = (hfdcan->Instance == FDCAN1) ? 0u : 1u;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u) {
        hw_fifo_lost[ch]++;
    }

    FDCAN_RxHeaderTypeDef hdr;
    frame_t f;

    /* Empty the whole hardware FIFO, so it has room for the next frames. */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, f.data) != HAL_OK) {
            break;
        }
        /* Converted per frame, AFTER reading it: the frame is surely older
         * than "now", so its age can never come out negative. */
        f.time_us = time_us_from_hw((uint16_t)hdr.RxTimestamp);
        f.id      = hdr.Identifier;
        f.flags   = 0u;
        if (hdr.IdType == FDCAN_EXTENDED_ID)              { f.flags |= FRAME_FLAG_EXT; }
        /* CAN FD has no remote frames: there this bit is only a copy of a reserved bit. */
        if ((hdr.RxFrameType == FDCAN_REMOTE_FRAME) &&
            (hdr.FDFormat == FDCAN_CLASSIC_CAN))          { f.flags |= FRAME_FLAG_RTR; }
        if (hdr.FDFormat == FDCAN_FD_CAN)                 { f.flags |= FRAME_FLAG_FD;  }
        if (hdr.BitRateSwitch == FDCAN_BRS_ON)            { f.flags |= FRAME_FLAG_BRS; }
        if (hdr.ErrorStateIndicator == FDCAN_ESI_PASSIVE) { f.flags |= FRAME_FLAG_ESI; }
        /* Classic CAN: DLC 9..15 is legal on the bus but still means 8 bytes. */
        const uint8_t dlc = (uint8_t)(hdr.DataLength & 0x0Fu);
        f.len = ((f.flags & FRAME_FLAG_FD) != 0u) ? frame_dlc_to_len(dlc) : ((dlc > 8u) ? 8u : dlc);
        (void)ringbuf_push(&rx_buf[ch], &f);   /* if full, ringbuf counts the drop */
    }
}
