/**
 * can_if.h - the two CAN channels (FDCAN1 = CAN1, FDCAN2 = CAN2).
 *
 * Bit timing, mode etc. come from CubeMX (MX_FDCANx_Init in fdcan.c).
 * This module adds what CubeMX cannot: the accept-all filter, the TX delay
 * compensation for fast CAN FD, the RX interrupt, and starts both channels.
 */
#ifndef CAN_IF_H
#define CAN_IF_H

#include <stdbool.h>
#include <stdint.h>
#include "frame.h"

#define CAN_IF_NUM_CH 2u   /* channel numbers used in code: 0 = CAN1, 1 = CAN2 */

void     can_if_init(void);                       /* call once, after MX_FDCANx_Init()          */
bool     can_if_started(uint8_t ch);              /* true if the channel started OK             */
bool     can_if_read(uint8_t ch, frame_t *out);   /* oldest received frame; false = none waiting */
uint32_t can_if_rx_dropped(uint8_t ch);           /* frames lost: ring buffer was full          */
uint32_t can_if_hw_fifo_lost(uint8_t ch);         /* frames lost: 3-frame hardware FIFO overflow */

#endif /* CAN_IF_H */
