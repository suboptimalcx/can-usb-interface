/**
 * can_if.h - the two CAN channels (FDCAN1 = CAN1, FDCAN2 = CAN2).
 *
 * Each channel has settings (bit rate, data bit rate, normal/silent mode,
 * automatic retransmission) that can only be changed while it is CLOSED.
 * can_if_open() applies them and joins the bus; can_if_close() leaves it.
 * At power-up both channels are closed, with S6 (500k), Y2 (2M), normal
 * mode and automatic retransmission on.
 */
#ifndef CAN_IF_H
#define CAN_IF_H

#include <stdbool.h>
#include <stdint.h>
#include "frame.h"

#define CAN_IF_NUM_CH 2u   /* channel numbers used in code: 0 = CAN1, 1 = CAN2 */

typedef enum {
    CAN_IF_OK = 0,
    CAN_IF_ERR_BAD_CH,        /* no such channel                               */
    CAN_IF_ERR_OPEN,          /* needs the channel closed                      */
    CAN_IF_ERR_CLOSED,        /* needs the channel open                        */
    CAN_IF_ERR_SILENT,        /* cannot send in silent mode                    */
    CAN_IF_ERR_UNSUPPORTED,   /* valid request, but this value is not supported */
    CAN_IF_ERR_TX_FULL,       /* the 3-frame TX FIFO is full                   */
    CAN_IF_ERR_HW             /* the FDCAN hardware refused (HAL error)        */
} can_if_result_t;

void can_if_init(void);   /* call once, after MX_FDCANx_Init(). Channels stay closed. */

/* Settings: only while the channel is closed. */
can_if_result_t can_if_set_bitrate(uint8_t ch, uint8_t code);       /* slcan S code (6 = 500k) */
can_if_result_t can_if_set_data_bitrate(uint8_t ch, uint8_t code);  /* Y code (2 = 2M)         */
can_if_result_t can_if_set_silent(uint8_t ch, bool silent);         /* M1 = silent             */
can_if_result_t can_if_set_auto_retx(uint8_t ch, bool on);          /* A1 = on                 */

can_if_result_t can_if_open(uint8_t ch);
can_if_result_t can_if_close(uint8_t ch);
can_if_result_t can_if_send(uint8_t ch, const frame_t *f);          /* queue into the TX FIFO  */
void            can_if_get_bus_status(uint8_t ch, bus_status_t *st);
void            can_if_recover(uint8_t ch);                         /* restart after bus-off   */

/* Receiving and counters. */
bool     can_if_read(uint8_t ch, frame_t *out);   /* oldest received frame; false = none waiting */
uint32_t can_if_rx_dropped(uint8_t ch);           /* frames lost: ring buffer was full           */
uint32_t can_if_hw_fifo_lost(uint8_t ch);         /* hardware RX FIFO overflow events            */
uint32_t can_if_tx_full(uint8_t ch);              /* sends rejected: TX FIFO was full            */

#endif /* CAN_IF_H */
