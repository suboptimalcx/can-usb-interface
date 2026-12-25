/**
 * gen.h - the traffic generator (spec: docs/protocol.md section 9).
 *
 * One start command -> many numbered CAN frames, sent by the main loop.
 * Each channel has its own generation.
 */
#ifndef GEN_H
#define GEN_H

#include <stdbool.h>
#include <stdint.h>
#include "can_tx.h"
#include "protocol.h"   /* gen_status_t */

void gen_init(void);   /* call once, after MX_TIM2_Init(). Starts the microsecond clock. */
void gen_poll(void);   /* as often as possible: queues the frames that are due           */

/* Start sending. 'header' gives id, flags and len (4..64); the data is filled
 * in here. count 0 = endless, rate 0 = as fast as possible. The caller checks
 * first that nothing is running and that no old frame waits in the TX FIFO. */
can_tx_result_t gen_start(uint8_t ch, const frame_t *header, uint32_t count, uint32_t rate);

/* Stop sending. Frames already in the TX FIFO still go out; if they cannot
 * (no ACK), they are dropped after 10 ms. This is the only place that waits.
 * Also empties the TX FIFO when nothing is running. */
void gen_stop(uint8_t ch);

bool gen_is_running(uint8_t ch);
void gen_get_status(uint8_t ch, gen_status_t *st);

#endif /* GEN_H */
