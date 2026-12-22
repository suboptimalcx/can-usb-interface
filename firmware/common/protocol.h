/**
 * protocol.h - the text protocol between PC and board (spec: docs/protocol.md).
 *
 * PURE code: no HAL, no hardware. It only turns things into text lines and
 * text lines into commands, so it can be unit-tested on the PC. Shared by
 * the reader PCB and the Nucleo generator (firmware/common/).
 *
 * Board -> PC lines (all end with \r\n):
 *   1t1238DEADBEEF001122330012D687   received frame (section 3)
 *   (empty line)                     OK reply
 *   \a<REASON>                       error reply
 *   V0.1.0                           version reply
 *   # INFO / # BUS / # STAT ...      status lines (section 6)
 *   # GEN ...                        generator result (section 9, Nucleo only)
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include "frame.h"

#define PROTOCOL_MAX_LINE    192u   /* output buffer size: longest line we write (~150) fits */
#define PROTOCOL_MAX_IN_LINE 160u   /* longest accepted PC -> board line (without \r\n)       */
#define PROTOCOL_NUM_CH      2u     /* channel digits accepted: '1'..'2'                      */

/* What a PC line asks for. */
typedef enum {
    CMD_NONE = 0,       /* empty line: ignore, no reply          */
    CMD_ERROR,          /* bad line: reply with cmd.err          */
    CMD_VERSION,        /* V                                     */
    CMD_INFO,           /* I                                     */
    CMD_BITRATE,        /* <ch>S<n>   value = n                  */
    CMD_DATA_BITRATE,   /* <ch>Y<n>   value = n                  */
    CMD_MODE,           /* <ch>M0/M1  value = 0 normal, 1 silent */
    CMD_AUTO_RETX,      /* <ch>A0/A1  value = 0 off, 1 on        */
    CMD_OPEN,           /* <ch>O                                 */
    CMD_CLOSE,          /* <ch>C                                 */
    CMD_SEND,           /* <ch><frame>  frame = the frame        */
    CMD_STATUS,         /* <ch>E                                 */
    CMD_GEN,            /* <ch>G<type><id><dlc><count><rate>: frame = header
                           (id, flags, len; no data), count, rate */
    CMD_GEN_STOP        /* <ch>G                                 */
} cmd_type_t;

/* Error reasons (section 5). */
typedef enum {
    PERR_NONE = 0,
    PERR_SYNTAX,
    PERR_UNKNOWN,
    PERR_BAD_CH,
    PERR_BAD_LEN,
    PERR_BAD_ID,
    PERR_OPEN,
    PERR_CLOSED,
    PERR_SILENT,
    PERR_UNSUPPORTED,
    PERR_TX_FULL,
    PERR_HW_FAIL,       /* the FDCAN hardware refused to start/configure the channel */
    PERR_BUSY           /* a generation is running on this channel (Nucleo)          */
} proto_err_t;

typedef struct {
    cmd_type_t  type;
    proto_err_t err;     /* only for CMD_ERROR                       */
    uint8_t     ch;      /* 0-based: 0 = CAN1 (only per-channel cmds) */
    uint8_t     value;   /* number after S / Y / M / A               */
    frame_t     frame;   /* CMD_SEND: the frame (time_us = 0)
                            CMD_GEN: header only, data not filled    */
    uint32_t    count;   /* CMD_GEN: frames to send, 0 = endless     */
    uint32_t    rate;    /* CMD_GEN: frames per second, 0 = max      */
} cmd_t;

/* Generator result, for "# GEN" lines (section 9). */
typedef enum {
    GEN_IDLE = 0,       /* nothing generated since power-up */
    GEN_RUNNING,
    GEN_DONE,           /* all frames have left the TX FIFO */
    GEN_STOPPED         /* ended early by <ch>G or <ch>C    */
} gen_state_t;

typedef struct {
    gen_state_t state;
    uint32_t    sent;     /* frames that really went out                    */
    uint32_t    t_start;  /* µs, first frame queued                         */
    uint32_t    t_end;    /* µs, TX FIFO empty / time of stop; 0 if running */
} gen_status_t;

/* Parse one PC line (without \r / \n). 'line' does not need a '\0'. */
void protocol_parse_line(const char *line, uint32_t len, cmd_t *out);

/* Formatters: each writes one complete line incl. \r\n into buf (at least
 * PROTOCOL_MAX_LINE bytes) and returns the number of characters written.
 * ch is always 0-based (0 = CAN1). */
uint32_t protocol_format_frame(char *buf, uint8_t ch, const frame_t *f);
uint32_t protocol_format_ok(char *buf);
uint32_t protocol_format_error(char *buf, proto_err_t err);
uint32_t protocol_format_version(char *buf, const char *fw);
uint32_t protocol_format_info(char *buf, const char *name, const char *fw, uint8_t num_ch);
uint32_t protocol_format_bus(char *buf, uint8_t ch, const bus_status_t *st);
uint32_t protocol_format_stats(char *buf, uint8_t ch, uint32_t hw_lost, uint32_t ring_drop,
                               uint32_t tx_full);
uint32_t protocol_format_gen(char *buf, uint8_t ch, const gen_status_t *st);

#endif /* PROTOCOL_H */
