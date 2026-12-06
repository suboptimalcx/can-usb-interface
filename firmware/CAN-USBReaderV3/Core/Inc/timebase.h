/**
 * timebase.h - microsecond clock for timestamps.
 *
 * TIM2: 32-bit, 1 MHz (one tick = 1 µs), wraps after about 71 minutes.
 *       This is "our" time: every timestamp sent to the PC is a TIM2 value.
 * TIM3: 16-bit, 1 MHz, wraps every 65.536 ms. The FDCAN hardware copies the
 *       TIM3 value into every received frame at its start of frame (SOF).
 */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

void     timebase_init(void);  /* starts TIM2 and TIM3; call once, before CAN starts */
uint32_t time_us(void);        /* current time in µs (safe to call from ISRs)        */

/* Converts a 16-bit FDCAN hardware timestamp (TIM3 value at SOF) into a
 * 32-bit TIM2 time. Only valid for frames less than 65 ms old. */
uint32_t time_us_from_hw(uint16_t hw_ts);

#endif /* TIMEBASE_H */
