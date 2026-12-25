/**
 * can_tx.h - the CAN side of the generator (FDCAN1 = CAN1, FDCAN2 = CAN2).
 *
 * Send only: received frames are thrown away by the hardware filter (the
 * FDCAN still ACKs them by itself).
 *
 * Settings can only be changed while a channel is CLOSED. At power-up both
 * channels are closed, with S6 (500k), Y2 (2M), normal mode and automatic
 * retransmission on.
 *
 * The code is a send-only copy of the reader PCB's can_if.c, which cannot be
 * shared as it is because it also contains the PCB's receive path.
 */
#ifndef CAN_TX_H
#define CAN_TX_H

#include <stdbool.h>
#include <stdint.h>
#include "frame.h"

#define CAN_TX_NUM_CH 2u   /* channel numbers used in code: 0 = CAN1, 1 = CAN2 */

typedef enum {
    CAN_TX_OK = 0,
    CAN_TX_ERR_BAD_CH,        /* no such channel                                */
    CAN_TX_ERR_OPEN,          /* needs the channel closed                       */
    CAN_TX_ERR_CLOSED,        /* needs the channel open                         */
    CAN_TX_ERR_SILENT,        /* cannot send in silent mode                     */
    CAN_TX_ERR_UNSUPPORTED,   /* valid request, but this value is not supported */
    CAN_TX_ERR_TX_FULL,       /* the 3-frame TX FIFO is full                    */
    CAN_TX_ERR_HW             /* the FDCAN hardware refused (HAL error)         */
} can_tx_result_t;

void can_tx_init(void);   /* call once, after MX_FDCANx_Init(). Channels stay closed. */

/* Settings: only while the channel is closed. */
can_tx_result_t can_tx_set_bitrate(uint8_t ch, uint8_t code);       /* slcan S code (6 = 500k) */
can_tx_result_t can_tx_set_data_bitrate(uint8_t ch, uint8_t code);  /* Y code (2 = 2M)         */
can_tx_result_t can_tx_set_silent(uint8_t ch, bool silent);         /* M1 = silent             */
can_tx_result_t can_tx_set_auto_retx(uint8_t ch, bool on);          /* A1 = on                 */

can_tx_result_t can_tx_open(uint8_t ch);
can_tx_result_t can_tx_close(uint8_t ch);                           /* also drops waiting frames */
can_tx_result_t can_tx_send(uint8_t ch, const frame_t *f);          /* queue into the TX FIFO    */
void            can_tx_get_bus_status(uint8_t ch, bus_status_t *st);
void            can_tx_recover(uint8_t ch);                         /* restart after bus-off     */
uint32_t        can_tx_full_count(uint8_t ch);                      /* sends rejected: FIFO full */

/* For the generator (gen.c). */
can_tx_result_t can_tx_check_ready(uint8_t ch);    /* OK, or why this channel cannot send          */
uint32_t        can_tx_free(uint8_t ch);           /* free TX FIFO slots, 0..3                     */
uint32_t        can_tx_pending(uint8_t ch);        /* frames queued but not sent yet, 0..3         */
uint32_t        can_tx_drop_pending(uint8_t ch);   /* throw them away; returns how many were lost  */

#endif /* CAN_TX_H */
