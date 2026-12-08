/**
 * protocol.h - turns frames into text lines for the PC.
 *
 * TEMPORARY format (the real one will be defined in docs/protocol.md):
 *
 *   <time_us> <ch> <id> <flags> <len> <data>\r\n
 *
 *   time_us  decimal, µs from TIM2 (wraps after ~71 min)
 *   ch       1 = CAN1, 2 = CAN2
 *   id       hex, 3 digits (11-bit) or 8 digits (29-bit)
 *   flags    letters, or "-" if none: X=extended R=remote F=FD B=BRS E=ESI
 *   len      decimal number of data bytes
 *   data     hex bytes, no spaces (left out for remote frames)
 *
 *   example: 12345678 1 123 - 8 DEADBEEF00112233
 *
 * Status line with the drop counters (totals since start, never reset):
 *
 *   # STAT <ch> hw_lost=<n> ring_drop=<n>\r\n
 *
 *   hw_lost    frames lost because the 3-frame hardware FIFO overflowed
 *   ring_drop  frames lost because this channel's ring buffer was full
 *
 *   example: # STAT 1 hw_lost=0 ring_drop=12
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include "frame.h"

#define PROTOCOL_MAX_LINE 192u   /* longest possible line, 64-byte FD frame included */

/* Writes one line into buf (at least PROTOCOL_MAX_LINE bytes).
 * ch is 0-based (0 = CAN1). Returns the number of characters written. */
uint32_t protocol_format_frame(char *buf, uint8_t ch, const frame_t *f);

/* Writes one "# STAT" line into buf (at least PROTOCOL_MAX_LINE bytes).
 * ch is 0-based (0 = CAN1). Returns the number of characters written. */
uint32_t protocol_format_stats(char *buf, uint8_t ch, uint32_t hw_lost, uint32_t ring_drop);

#endif /* PROTOCOL_H */
