/**
 * can_if.c - the two CAN channels.
 *
 * Receive path:
 *   frame on the bus -> FDCAN hardware RX FIFO0 (only 3 frames!) -> interrupt
 *   -> HAL_FDCAN_RxFifo0Callback() copies it + timestamp into this channel's
 *   ring buffer -> the main loop takes it out with can_if_read().
 */
#include "can_if.h"
#include "fdcan.h"
#include "ringbuf.h"
#include "timebase.h"

/* TX delay compensation offset (in FDCAN clock periods), needed to SEND
 * CAN FD frames with a data phase above 1 Mbit/s. 31 = data prescaler (1)
 * x data seg1 (31), i.e. the data-phase sample point. */
#define TDC_OFFSET 31u

static FDCAN_HandleTypeDef *const ch_handle[CAN_IF_NUM_CH] = { &hfdcan1, &hfdcan2 };

static ringbuf_t         rx_buf[CAN_IF_NUM_CH];      /* one per channel: one writer, one reader */
static volatile uint32_t hw_fifo_lost[CAN_IF_NUM_CH];
static bool              started[CAN_IF_NUM_CH];

/* CAN FD length code (DLC 0..15) -> number of data bytes */
static const uint8_t dlc_to_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

static bool channel_start(FDCAN_HandleTypeDef *h)
{
    /* Accept every standard and extended frame (also remote frames) into RX FIFO0. */
    if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return false;
    }
    if (HAL_FDCAN_ConfigTxDelayCompensation(h, TDC_OFFSET, 0u) != HAL_OK) {
        return false;
    }
    if (HAL_FDCAN_EnableTxDelayCompensation(h) != HAL_OK) {
        return false;
    }
    /* Hardware timestamp: at the start of every frame, the FDCAN copies the
     * TIM3 counter (1 MHz) into the frame. The internal counter is not used
     * because it counts CAN bit times, which change length in CAN FD's fast
     * data phase. Must be set before HAL_FDCAN_Start(). */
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

void can_if_init(void)
{
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        started[ch] = channel_start(ch_handle[ch]);
    }
}

bool can_if_started(uint8_t ch)
{
    return (ch < CAN_IF_NUM_CH) && started[ch];
}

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
        f.len     = dlc_to_len[hdr.DataLength & 0x0Fu];
        f.flags   = 0u;
        if (hdr.IdType == FDCAN_EXTENDED_ID)              { f.flags |= FRAME_FLAG_EXT; }
        if (hdr.RxFrameType == FDCAN_REMOTE_FRAME)        { f.flags |= FRAME_FLAG_RTR; }
        if (hdr.FDFormat == FDCAN_FD_CAN)                 { f.flags |= FRAME_FLAG_FD;  }
        if (hdr.BitRateSwitch == FDCAN_BRS_ON)            { f.flags |= FRAME_FLAG_BRS; }
        if (hdr.ErrorStateIndicator == FDCAN_ESI_PASSIVE) { f.flags |= FRAME_FLAG_ESI; }
        (void)ringbuf_push(&rx_buf[ch], &f);   /* if full, ringbuf counts the drop */
    }
}
