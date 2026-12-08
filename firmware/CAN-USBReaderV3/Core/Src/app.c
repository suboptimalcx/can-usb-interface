/**
 * app.c - main-loop jobs.
 *
 * app_poll() never waits: it moves frames from the ring buffers into text
 * (out_buf) as long as there is room, then lets USB send if it is free.
 * If out_buf is full, frames simply stay in the ring buffers until later.
 *
 * Every 100 ms it also checks the drop counters and sends a "# STAT" line
 * for each channel whose counters changed.
 */
#include "app.h"
#include <stdbool.h>
#include <string.h>
#include "main.h"   /* HAL_GetTick() */
#include "can_if.h"
#include "protocol.h"
#include "timebase.h"
#include "usb_out.h"

#define STATS_PERIOD_MS 100u

static char     line[PROTOCOL_MAX_LINE];
static uint32_t last_stats_ms;
static uint32_t reported_hw_lost[CAN_IF_NUM_CH];     /* values in the last STAT line sent */
static uint32_t reported_ring_drop[CAN_IF_NUM_CH];

void app_init(void)
{
    timebase_init();
    can_if_init();

    /* Report a channel that failed to start. The text waits in out_buf
     * until the PC reads it. */
    static const char *const fail_msg[CAN_IF_NUM_CH] = { "# CAN1 start FAILED\r\n",
                                                         "# CAN2 start FAILED\r\n" };
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        if (!can_if_started(ch)) {
            (void)usb_out_write(fail_msg[ch], strlen(fail_msg[ch]));
        }
    }
}

/* Send a STAT line for every channel whose counters changed since the last
 * report. Returns false if a line did not fit into out_buf: then the check
 * stays "due" and is simply tried again on the next app_poll(). Nothing is
 * lost, because the line always carries the totals. */
static bool report_stats(void)
{
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        const uint32_t hw_lost   = can_if_hw_fifo_lost(ch);
        const uint32_t ring_drop = can_if_rx_dropped(ch);

        if ((hw_lost == reported_hw_lost[ch]) && (ring_drop == reported_ring_drop[ch])) {
            continue;   /* nothing new on this channel */
        }
        if (usb_out_free() < PROTOCOL_MAX_LINE) {
            return false;
        }
        const uint32_t n = protocol_format_stats(line, ch, hw_lost, ring_drop);
        (void)usb_out_write(line, n);
        reported_hw_lost[ch]   = hw_lost;
        reported_ring_drop[ch] = ring_drop;
    }
    return true;
}

void app_poll(void)
{
    frame_t f;
    bool progress = true;

    /* 1) Drop counters first, so a STAT line gets into out_buf before frames
     *    fill it up again. */
    if ((HAL_GetTick() - last_stats_ms) >= STATS_PERIOD_MS) {
        if (report_stats()) {
            last_stats_ms = HAL_GetTick();
        }
    }

    /* 2) Frames. Take one frame per channel in turn, so a busy CAN1 cannot
     *    starve CAN2. Only take a frame if its line is sure to fit. */
    while (progress) {
        progress = false;
        for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
            if ((usb_out_free() >= PROTOCOL_MAX_LINE) && can_if_read(ch, &f)) {
                const uint32_t n = protocol_format_frame(line, ch, &f);
                (void)usb_out_write(line, n);
                progress = true;
            }
        }
    }

    /* 3) Hand the text to USB if it is free. */
    usb_out_flush();
}
