/**
 * ringbuf.h - frame queue between ONE writer (an interrupt) and ONE reader
 * (the main loop). Because each side only changes its own index, no
 * locking is needed.
 *
 * When the buffer is full, the NEW frame is dropped and counted.
 */
#ifndef RINGBUF_H
#define RINGBUF_H

#include <stdbool.h>
#include <stdint.h>
#include "frame.h"

#define RINGBUF_SLOTS 128u   /* must be a power of two (64, 128, 256, ...) */

typedef struct {
    frame_t           slot[RINGBUF_SLOTS];
    volatile uint32_t head;      /* next free slot; only the writer changes it   */
    volatile uint32_t tail;      /* oldest frame; only the reader changes it     */
    volatile uint32_t dropped;   /* frames lost because the buffer was full      */
} ringbuf_t;

bool ringbuf_push(ringbuf_t *rb, const frame_t *f);   /* writer (ISR): false = full, frame dropped */
bool ringbuf_pop(ringbuf_t *rb, frame_t *out);        /* reader (main): false = empty              */

#endif /* RINGBUF_H */
