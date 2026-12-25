/**
 * gen.c - the traffic generator (spec: docs/protocol.md section 9).
 *
 * No timer interrupt: the main loop calls gen_poll() every few microseconds,
 * and the 3-frame hardware TX FIFO bridges the time in between.
 *
 * Frame number i is due i / rate seconds after the start. It is always
 * calculated from i, never by adding up rounded steps, so 3000 frames/s stay
 * exactly 3000 (333.33 us apart, not 333).
 */
#include "gen.h"
#include "main.h"   /* HAL_GetTick() */
#include "tim.h"

#define SEQ_BYTES     4u    /* data[0..3] = sequence number      */
#define STOP_DRAIN_MS 10u   /* 3 x FD 64 B at 500k need ~4.5 ms  */

typedef struct {
    frame_t      frame;     /* next frame: only the sequence number changes  */
    uint32_t     count;     /* frames to send, 0 = endless                   */
    uint32_t     rate;      /* frames per second, 0 = as fast as possible    */
    uint64_t     queued;    /* frames put into the TX FIFO so far            */
    uint64_t     elapsed;   /* us since the start; 64 bits: never wraps      */
    uint64_t     next_due;  /* 'elapsed' value at which the next frame is due */
    uint32_t     last_us;   /* TIM2 value when 'elapsed' was last updated    */
    gen_status_t st;        /* state and result, as reported to the PC       */
} gen_t;

static gen_t gen[CAN_TX_NUM_CH];   /* all zero at power-up = GEN_IDLE */

/* Microseconds since power-up. TIM2 is 32-bit, so this wraps after ~71 min. */
static uint32_t time_us(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

void gen_init(void)
{
    (void)HAL_TIM_Base_Start(&htim2);   /* CubeMX only configures the timer */
}

/* ======================================================================= */
/* Start / stop                                                            */
/* ======================================================================= */

can_tx_result_t gen_start(uint8_t ch, const frame_t *header, uint32_t count, uint32_t rate)
{
    const can_tx_result_t r = can_tx_check_ready(ch);
    if (r != CAN_TX_OK) { return r; }

    gen_t *const g = &gen[ch];
    g->frame = *header;
    for (uint8_t i = SEQ_BYTES; i < g->frame.len; i++) {
        g->frame.data[i] = i;           /* 04 05 06 ... = the byte's own position */
    }
    g->count      = count;
    g->rate       = rate;
    g->queued     = 0u;
    g->elapsed    = 0u;
    g->next_due   = 0u;                 /* frame 0 is due immediately */
    g->last_us    = time_us();
    g->st.state   = GEN_RUNNING;
    g->st.sent    = 0u;
    g->st.t_start = g->last_us;
    g->st.t_end   = 0u;
    return CAN_TX_OK;
}

/* The generation is over: store the final result. */
static void finish(gen_t *g, uint32_t sent)
{
    const bool complete = (g->count != 0u) && (sent == g->count);
    g->st.sent  = sent;
    g->st.t_end = time_us();
    g->st.state = complete ? GEN_DONE : GEN_STOPPED;
}

void gen_stop(uint8_t ch)
{
    if (ch >= CAN_TX_NUM_CH) {
        return;
    }
    /* Let the last frames go out. */
    const uint32_t start = HAL_GetTick();
    while ((can_tx_pending(ch) != 0u) && ((HAL_GetTick() - start) <= STOP_DRAIN_MS)) {
    }
    /* Still not empty: nobody ACKs. Throw the rest away. */
    uint32_t dropped = 0u;
    if (can_tx_pending(ch) != 0u) {
        dropped = can_tx_drop_pending(ch);
    }
    if (gen[ch].st.state == GEN_RUNNING) {
        finish(&gen[ch], (uint32_t)gen[ch].queued - dropped);
    }
}

/* ======================================================================= */
/* Sending                                                                 */
/* ======================================================================= */

static bool all_queued(const gen_t *g)
{
    return (g->count != 0u) && (g->queued >= g->count);
}

/* Put the current sequence number into data[0..3], most significant byte first. */
static void write_seq(gen_t *g)
{
    const uint32_t seq = (uint32_t)g->queued;
    g->frame.data[0] = (uint8_t)(seq >> 24);
    g->frame.data[1] = (uint8_t)(seq >> 16);
    g->frame.data[2] = (uint8_t)(seq >> 8);
    g->frame.data[3] = (uint8_t)seq;
}

static void poll_channel(uint8_t ch)
{
    gen_t *const g = &gen[ch];
    if (g->st.state != GEN_RUNNING) {
        return;
    }

    /* Add the time since the last call. The 32-bit subtraction is also right
     * when TIM2 wrapped in between. */
    const uint32_t now = time_us();
    g->elapsed += (uint32_t)(now - g->last_us);
    g->last_us  = now;

    /* Finished only when the last frame has really left the TX FIFO. */
    if (all_queued(g)) {
        if (can_tx_pending(ch) == 0u) {
            finish(g, (uint32_t)g->queued);
        }
        return;
    }

    /* Queue every frame that is due, as long as there is room. With rate 0,
     * next_due stays 0, so every frame is due at once. */
    while (!all_queued(g) && (g->elapsed >= g->next_due) && (can_tx_free(ch) != 0u)) {
        write_seq(g);
        if (can_tx_send(ch, &g->frame) != CAN_TX_OK) {
            break;                      /* same frame again on the next call */
        }
        g->queued++;
        if (g->rate != 0u) {
            g->next_due = (g->queued * 1000000u) / g->rate;
        }
    }
}

void gen_poll(void)
{
    for (uint8_t ch = 0u; ch < CAN_TX_NUM_CH; ch++) {
        poll_channel(ch);
    }
}

/* ======================================================================= */
/* Status                                                                  */
/* ======================================================================= */

bool gen_is_running(uint8_t ch)
{
    return (ch < CAN_TX_NUM_CH) && (gen[ch].st.state == GEN_RUNNING);
}

void gen_get_status(uint8_t ch, gen_status_t *st)
{
    if (ch >= CAN_TX_NUM_CH) {
        *st = (gen_status_t){ GEN_IDLE, 0u, 0u, 0u };
        return;
    }
    *st = gen[ch].st;
    if (st->state == GEN_RUNNING) {     /* queued frames still waiting are not sent yet */
        st->sent = (uint32_t)gen[ch].queued - can_tx_pending(ch);
    }
}
