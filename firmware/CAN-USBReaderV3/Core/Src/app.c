/**
 * app.c - main-loop jobs.
 *
 * app_poll() never waits. Each pass it:
 *   1) sends "# INFO" when a PC program has just opened the COM port,
 *   2) runs PC commands (one reply each), but only while out_buf surely has
 *      room for the reply - otherwise the command waits in usb_in,
 *   3) every 100 ms checks each channel's bus state: sends "# BUS" when it
 *      changed, restarts a channel that went bus-off, sets the LEDs;
 *      then sends a "# STAT" line for each channel whose counters changed,
 *   4) moves received frames into out_buf while there is room,
 *   5) hands out_buf to USB if USB is free, and updates the LEDs.
 */
#include "app.h"
#include <stdbool.h>
#include "main.h"   /* HAL_GetTick() */
#include "can_if.h"
#include "led.h"
#include "protocol.h"
#include "timebase.h"
#include "usb_in.h"
#include "usb_out.h"

#define FW_VERSION      "0.1.0"
#define BOARD_NAME      "CAN-USB-Interface"
#define STATS_PERIOD_MS 100u

/* A command's reply is at most two lines (<ch>E: "# BUS" + "# STAT"). */
#define REPLY_RESERVE   (2u * PROTOCOL_MAX_LINE)

static char     out_line[PROTOCOL_MAX_LINE];      /* one line being formatted        */
static char     in_line[PROTOCOL_MAX_IN_LINE];    /* one PC line being received      */
static bool     info_pending;                     /* "# INFO" still to be sent       */
static uint32_t last_stats_ms;
static uint32_t reported_hw_lost[CAN_IF_NUM_CH];  /* values in the last STAT line sent */
static uint32_t reported_ring_drop[CAN_IF_NUM_CH];
static uint32_t reported_tx_full[CAN_IF_NUM_CH];
static bus_state_t reported_state[CAN_IF_NUM_CH]; /* state in the last BUS line (or baseline) */

void app_init(void)
{
    timebase_init();
    can_if_init();     /* both channels stay closed until the PC sends <ch>O */
    led_init();
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        reported_state[ch] = BUS_CLOSED;
    }
}

/* ======================================================================= */
/* Replies and status lines                                                */
/* ======================================================================= */

static void write_line(uint32_t n)
{
    (void)usb_out_write(out_line, n);   /* callers made sure there is room */
}

static void reply_error(proto_err_t err)
{
    write_line(protocol_format_error(out_line, err));
}

/* OK -> empty line, anything else -> \a<REASON>. */
static void reply_result(can_if_result_t r)
{
    switch (r) {
    case CAN_IF_OK:              write_line(protocol_format_ok(out_line)); break;
    case CAN_IF_ERR_BAD_CH:      reply_error(PERR_BAD_CH);      break;
    case CAN_IF_ERR_OPEN:        reply_error(PERR_OPEN);        break;
    case CAN_IF_ERR_CLOSED:      reply_error(PERR_CLOSED);      break;
    case CAN_IF_ERR_SILENT:      reply_error(PERR_SILENT);      break;
    case CAN_IF_ERR_UNSUPPORTED: reply_error(PERR_UNSUPPORTED); break;
    case CAN_IF_ERR_TX_FULL:     reply_error(PERR_TX_FULL);     break;
    default:                     reply_error(PERR_HW_FAIL);     break;
    }
}

/* "# STAT" line with the current totals; remembers them as reported. */
static void write_stats(uint8_t ch)
{
    reported_hw_lost[ch]   = can_if_hw_fifo_lost(ch);
    reported_ring_drop[ch] = can_if_rx_dropped(ch);
    reported_tx_full[ch]   = can_if_tx_full(ch);
    write_line(protocol_format_stats(out_line, ch, reported_hw_lost[ch],
                                     reported_ring_drop[ch], reported_tx_full[ch]));
}

static bool stats_changed(uint8_t ch)
{
    return (can_if_hw_fifo_lost(ch) != reported_hw_lost[ch]) ||
           (can_if_rx_dropped(ch)   != reported_ring_drop[ch]) ||
           (can_if_tx_full(ch)      != reported_tx_full[ch]);
}

/* Send a STAT line for every channel whose counters changed. Returns false
 * if a line did not fit: then the check stays "due" and is tried again on the
 * next app_poll(). Nothing is lost, because the line always carries totals. */
static bool report_stats(void)
{
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        if (!stats_changed(ch)) {
            continue;
        }
        if (usb_out_free() < PROTOCOL_MAX_LINE) {
            return false;
        }
        write_stats(ch);
    }
    return true;
}

/* Bus state check for every channel (every 100 ms):
 *  - LED: off when closed or bus-off, else on (errors are shown via "# BUS").
 *  - Bus-off: restart the channel (at most once per check, so a broken bus
 *    cannot cause a tight restart loop).
 *  - "# BUS" line when the state differs from the last one reported.
 * Returns false if a line did not fit; the whole check is repeated on the
 * next app_poll() (restarting again is harmless). */
static bool report_bus(void)
{
    for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
        bus_status_t st;
        can_if_get_bus_status(ch, &st);

        led_set_mode(ch, ((st.state == BUS_CLOSED) || (st.state == BUS_OFF)) ? LED_OFF : LED_ON);

        if (st.state == BUS_OFF) {
            can_if_recover(ch);
        }

        if (st.state != reported_state[ch]) {
            if (usb_out_free() < PROTOCOL_MAX_LINE) {
                return false;
            }
            write_line(protocol_format_bus(out_line, ch, &st));
            reported_state[ch] = st.state;
        }
    }
    return true;
}

/* ======================================================================= */
/* Commands                                                                */
/* ======================================================================= */

static void handle_command(const char *line, uint32_t len)
{
    cmd_t cmd;
    protocol_parse_line(line, len, &cmd);

    switch (cmd.type) {
    case CMD_NONE:
        break;                                    /* empty line: no reply */
    case CMD_ERROR:
        reply_error(cmd.err);
        break;
    case CMD_VERSION:
        write_line(protocol_format_version(out_line, FW_VERSION));
        break;
    case CMD_INFO:
        write_line(protocol_format_info(out_line, BOARD_NAME, FW_VERSION, CAN_IF_NUM_CH));
        break;
    case CMD_BITRATE:
        reply_result(can_if_set_bitrate(cmd.ch, cmd.value));
        break;
    case CMD_DATA_BITRATE:
        reply_result(can_if_set_data_bitrate(cmd.ch, cmd.value));
        break;
    case CMD_MODE:
        reply_result(can_if_set_silent(cmd.ch, cmd.value == 1u));
        break;
    case CMD_AUTO_RETX:
        reply_result(can_if_set_auto_retx(cmd.ch, cmd.value == 1u));
        break;
    case CMD_OPEN: {
        /* Opening is not reported as a state change (the OK reply says it).
         * Baseline = ACTIVE, so opening straight into WARNING/PASSIVE (error
         * counters survive close/open) is still reported by report_bus(). */
        const can_if_result_t r = can_if_open(cmd.ch);
        if (r == CAN_IF_OK) {
            reported_state[cmd.ch] = BUS_ACTIVE;
            led_set_mode(cmd.ch, LED_ON);
        }
        reply_result(r);
        break;
    }
    case CMD_CLOSE: {
        const can_if_result_t r = can_if_close(cmd.ch);
        if (r == CAN_IF_OK) {
            reported_state[cmd.ch] = BUS_CLOSED;
            led_set_mode(cmd.ch, LED_OFF);
        }
        reply_result(r);
        break;
    }
    case CMD_SEND: {
        const can_if_result_t r = can_if_send(cmd.ch, &cmd.frame);
        if (r == CAN_IF_OK) {
            led_activity(cmd.ch);
        }
        reply_result(r);
        break;
    }
    case CMD_STATUS: {
        bus_status_t st;
        can_if_get_bus_status(cmd.ch, &st);
        write_line(protocol_format_bus(out_line, cmd.ch, &st));
        write_stats(cmd.ch);
        if (cmd.ch < CAN_IF_NUM_CH) {
            reported_state[cmd.ch] = st.state;   /* the PC has seen this state now */
        }
        break;
    }
    case CMD_GEN:
    case CMD_GEN_STOP:
        reply_error(PERR_UNSUPPORTED);            /* generator commands: Nucleo only */
        break;
    default:
        reply_error(PERR_UNKNOWN);
        break;
    }
}

/* ======================================================================= */
/* Main loop                                                               */
/* ======================================================================= */

void app_poll(void)
{
    frame_t f;
    bool progress = true;

    usb_in_poll();   /* let USB receive again if it was paused for lack of room */

    /* 1) Port just opened -> "# INFO" (waits if out_buf has no room yet). */
    if (usb_in_take_port_opened()) {
        info_pending = true;
    }
    if (info_pending && (usb_out_free() >= PROTOCOL_MAX_LINE)) {
        write_line(protocol_format_info(out_line, BOARD_NAME, FW_VERSION, CAN_IF_NUM_CH));
        info_pending = false;
    }

    /* 2) Commands: only take one when its reply surely fits. */
    while (usb_out_free() >= REPLY_RESERVE) {
        uint32_t len = 0u;
        const usb_in_result_t r = usb_in_getline(in_line, sizeof(in_line), &len);
        if (r == USB_IN_NONE) {
            break;
        }
        if (r == USB_IN_TOO_LONG) {
            reply_error(PERR_SYNTAX);
        } else {
            handle_command(in_line, len);
        }
    }

    /* 3) Bus state + drop counters, before frames, so they are not starved. */
    if ((HAL_GetTick() - last_stats_ms) >= STATS_PERIOD_MS) {
        if (report_bus() && report_stats()) {
            last_stats_ms = HAL_GetTick();
        }
    }

    /* 4) Frames. Take one frame per channel in turn, so a busy CAN1 cannot
     *    starve CAN2. Only take a frame if its line is sure to fit. */
    while (progress) {
        progress = false;
        for (uint8_t ch = 0u; ch < CAN_IF_NUM_CH; ch++) {
            if ((usb_out_free() >= PROTOCOL_MAX_LINE) && can_if_read(ch, &f)) {
                write_line(protocol_format_frame(out_line, ch, &f));
                led_activity(ch);
                progress = true;
            }
        }
    }

    /* 5) Hand the text to USB if it is free. */
    usb_out_flush();
    led_poll(HAL_GetTick());
}
