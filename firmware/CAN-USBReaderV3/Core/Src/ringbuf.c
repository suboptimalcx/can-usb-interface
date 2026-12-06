/**
 * ringbuf.c - single-writer / single-reader frame queue.
 *
 * head and tail only ever count up (and wrap at 2^32). "head - tail" is
 * the number of frames inside, and "index & (SLOTS - 1)" picks the slot.
 * That is why SLOTS must be a power of two.
 */
#include "ringbuf.h"
#include "main.h"   /* for __DMB() */

_Static_assert((RINGBUF_SLOTS & (RINGBUF_SLOTS - 1u)) == 0u, "RINGBUF_SLOTS must be a power of two");

bool ringbuf_push(ringbuf_t *rb, const frame_t *f)
{
    const uint32_t head = rb->head;
    if ((head - rb->tail) >= RINGBUF_SLOTS) {
        rb->dropped++;                 /* full: drop the newest frame, count it */
        return false;
    }
    rb->slot[head & (RINGBUF_SLOTS - 1u)] = *f;
    __DMB();                           /* frame must be fully written before the reader sees it */
    rb->head = head + 1u;
    return true;
}

bool ringbuf_pop(ringbuf_t *rb, frame_t *out)
{
    const uint32_t tail = rb->tail;
    if (tail == rb->head) {
        return false;                  /* empty */
    }
    *out = rb->slot[tail & (RINGBUF_SLOTS - 1u)];
    __DMB();                           /* finish copying before the writer may reuse the slot */
    rb->tail = tail + 1u;
    return true;
}
