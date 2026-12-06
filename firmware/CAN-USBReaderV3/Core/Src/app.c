/**
 * app.c - main-loop jobs.
 *
 * app_poll() never waits: it moves frames from the ring buffers into text
 * (out_buf) as long as there is room, then lets USB send if it is free.
 * If out_buf is full, frames simply stay in the ring buffers until later.
 */
#include "app.h"
#include <stdbool.h>
#include <string.h>
#include "can_if.h"
#include "protocol.h"
#include "timebase.h"
#include "usb_out.h"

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

void app_poll(void)
{
    static char line[PROTOCOL_MAX_LINE];
    frame_t f;
    bool progress = true;

    /* Take one frame per channel in turn, so a busy CAN1 cannot starve CAN2.
     * Only take a frame if its line is sure to fit into out_buf. */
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

    usb_out_flush();
}
