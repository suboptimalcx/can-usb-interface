/**
 * app.c - main-loop jobs of the traffic generator.
 *
 * app_poll() never waits. Each pass it:
 *   1) runs PC commands (one reply each), but only while out_buf surely has
 *      room for the reply - otherwise the command waits in uart_io,
 *   2) every 100 ms checks each channel's bus state: sends "# BUS" when it
 *      changed, restarts a channel that went bus-off; then sends a "# STAT"
 *      line for each channel whose counter changed,
 *   3) hands out_buf to the UART if it is free.
 */
#include "app.h"
#include <stdbool.h>
#include "main.h"   /* HAL_GetTick() */
#include "can_tx.h"
#include "protocol.h"
#include "uart_io.h"

#define FW_VERSION      "0.1.0"
#define BOARD_NAME      "CAN-Generator"
#define CHECK_PERIOD_MS 100u

/* A command's reply is at most two lines (<ch>E: "# BUS" + "# STAT"). */
#define REPLY_RESERVE   (2u * PROTOCOL_MAX_LINE)

static char        out_line[PROTOCOL_MAX_LINE];      /* one line being formatted      */
static char        in_line[PROTOCOL_MAX_IN_LINE];    /* one PC line being received    */
static uint32_t    last_check_ms;
static uint32_t    reported_tx_full[CAN_TX_NUM_CH];  /* value in the last STAT line   */
static bus_state_t reported_state[CAN_TX_NUM_CH];    /* state the PC last heard about */

void app_init(void)
{
    can_tx_init();     /* both channels stay closed until the PC sends <ch>O */
    for (uint8_t ch = 0u; ch < CAN_TX_NUM_CH; ch++) {
        reported_state[ch] = BUS_CLOSED;
    }
    uart_io_init();
}

/* ======================================================================= */
/* Replies and status lines                                                */
/* ======================================================================= */

static void write_line(uint32_t n)
{
    (void)uart_io_write(out_line, n);   /* callers made sure there is room */
}

static void reply_error(proto_err_t err)
{
    write_line(protocol_format_error(out_line, err));
}

/* OK -> empty line, anything else -> \a<REASON>. */
static void reply_result(can_tx_result_t r)
{
    switch (r) {
    case CAN_TX_OK:              write_line(protocol_format_ok(out_line)); break;
    case CAN_TX_ERR_BAD_CH:      reply_error(PERR_BAD_CH);      break;
    case CAN_TX_ERR_OPEN:        reply_error(PERR_OPEN);        break;
    case CAN_TX_ERR_CLOSED:      reply_error(PERR_CLOSED);      break;
    case CAN_TX_ERR_SILENT:      reply_error(PERR_SILENT);      break;
    case CAN_TX_ERR_UNSUPPORTED: reply_error(PERR_UNSUPPORTED); break;
    case CAN_TX_ERR_TX_FULL:     reply_error(PERR_TX_FULL);     break;
    default:                     reply_error(PERR_HW_FAIL);     break;
    }
}

/* "# STAT" line. The two receive counters are always 0: we do not receive. */
static void write_stats(uint8_t ch)
{
    reported_tx_full[ch] = can_tx_full_count(ch);
    write_line(protocol_format_stats(out_line, ch, 0u, 0u, reported_tx_full[ch]));
}

/* The 100 ms check. Returns false if a line did not fit: then the whole check
 * is repeated on the next app_poll(), so no change is missed. Bus-off restarts
 * happen at most about once per check, so a broken bus cannot cause a tight loop. */
static bool check_channels(void)
{
    for (uint8_t ch = 0u; ch < CAN_TX_NUM_CH; ch++) {
        bus_status_t st;
        can_tx_get_bus_status(ch, &st);
        if (st.state == BUS_OFF) {
            can_tx_recover(ch);
        }
        if (st.state != reported_state[ch]) {
            if (uart_io_free() < PROTOCOL_MAX_LINE) {
                return false;
            }
            write_line(protocol_format_bus(out_line, ch, &st));
            reported_state[ch] = st.state;
        }
        if (can_tx_full_count(ch) != reported_tx_full[ch]) {
            if (uart_io_free() < PROTOCOL_MAX_LINE) {
                return false;
            }
            write_stats(ch);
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
        write_line(protocol_format_info(out_line, BOARD_NAME, FW_VERSION, CAN_TX_NUM_CH));
        break;
    case CMD_BITRATE:
        reply_result(can_tx_set_bitrate(cmd.ch, cmd.value));
        break;
    case CMD_DATA_BITRATE:
        reply_result(can_tx_set_data_bitrate(cmd.ch, cmd.value));
        break;
    case CMD_MODE:
        reply_result(can_tx_set_silent(cmd.ch, cmd.value == 1u));
        break;
    case CMD_AUTO_RETX:
        reply_result(can_tx_set_auto_retx(cmd.ch, cmd.value == 1u));
        break;
    case CMD_OPEN: {
        /* The OK reply already says "open", so ACTIVE is not reported again.
         * Opening straight into WARNING/PASSIVE (error counters survive
         * close/open) is still reported by check_channels(). */
        const can_tx_result_t r = can_tx_open(cmd.ch);
        if (r == CAN_TX_OK) {
            reported_state[cmd.ch] = BUS_ACTIVE;
        }
        reply_result(r);
        break;
    }
    case CMD_CLOSE: {
        const can_tx_result_t r = can_tx_close(cmd.ch);
        if (r == CAN_TX_OK) {
            reported_state[cmd.ch] = BUS_CLOSED;
        }
        reply_result(r);
        break;
    }
    case CMD_SEND:
        reply_result(can_tx_send(cmd.ch, &cmd.frame));
        break;
    case CMD_STATUS: {
        bus_status_t st;
        can_tx_get_bus_status(cmd.ch, &st);
        write_line(protocol_format_bus(out_line, cmd.ch, &st));
        write_stats(cmd.ch);
        reported_state[cmd.ch] = st.state;        /* the PC has seen this state now */
        break;
    }
    case CMD_GEN:
    case CMD_GEN_STOP:
        reply_error(PERR_UNSUPPORTED);            /* the generator itself comes in step 5 */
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
    /* 1) Commands: only take one when its reply surely fits. */
    while (uart_io_free() >= REPLY_RESERVE) {
        uint32_t len = 0u;
        const uart_io_result_t r = uart_io_getline(in_line, sizeof(in_line), &len);
        if (r == UART_IO_NONE) {
            break;
        }
        if (r == UART_IO_BAD) {
            reply_error(PERR_SYNTAX);
        } else {
            handle_command(in_line, len);
        }
    }

    /* 2) Bus state + counter. */
    if ((HAL_GetTick() - last_check_ms) >= CHECK_PERIOD_MS) {
        if (check_channels()) {
            last_check_ms = HAL_GetTick();
        }
    }

    /* 3) Hand the text to the UART if it is free. */
    uart_io_flush();
}
