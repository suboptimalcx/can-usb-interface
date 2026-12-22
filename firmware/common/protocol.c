/**
 * protocol.c - text protocol PC <-> board (spec: docs/protocol.md).
 *
 * Pure code (no HAL). Small hand-written number printers are used instead
 * of printf(), because this runs for every frame and printf() is slow.
 */
#include "protocol.h"
#include <stdbool.h>

/* ======================================================================= */
/* Small writers                                                           */
/* ======================================================================= */

static const char hex_digit[16] = { '0', '1', '2', '3', '4', '5', '6', '7',
                                    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F' };

/* Write 'value' as exactly 'digits' hex characters. Returns chars written. */
static uint32_t put_hex(char *p, uint32_t value, uint32_t digits)
{
    for (uint32_t i = 0u; i < digits; i++) {
        p[digits - 1u - i] = hex_digit[value & 0x0Fu];
        value >>= 4;
    }
    return digits;
}

/* Write 'value' in decimal, no leading zeros. Returns chars written. */
static uint32_t put_dec(char *p, uint32_t value)
{
    char tmp[10];                 /* 4294967295 has 10 digits */
    uint32_t n = 0u;
    do {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0u);
    for (uint32_t i = 0u; i < n; i++) {
        p[i] = tmp[n - 1u - i];   /* digits came out backwards: reverse */
    }
    return n;
}

/* Copy a text string (without its ending '\0'). Returns chars written. */
static uint32_t put_str(char *p, const char *s)
{
    uint32_t n = 0u;
    while (s[n] != '\0') {
        p[n] = s[n];
        n++;
    }
    return n;
}

/* ======================================================================= */
/* Board -> PC                                                             */
/* ======================================================================= */

/* <ch><type><id><dlc><data><time>[E]   e.g. 1t1238DEADBEEF001122330012D687 */
uint32_t protocol_format_frame(char *buf, uint8_t ch, const frame_t *f)
{
    char *p = buf;
    const bool ext = (f->flags & FRAME_FLAG_EXT) != 0u;
    const bool rtr = (f->flags & FRAME_FLAG_RTR) != 0u;
    const uint8_t len = (f->len <= FRAME_MAX_DATA) ? f->len : FRAME_MAX_DATA;

    /* Type letter: FD? (BRS? b : d) : (RTR? r : t); uppercase = extended ID. */
    char type;
    if ((f->flags & FRAME_FLAG_FD) != 0u) {
        type = ((f->flags & FRAME_FLAG_BRS) != 0u) ? 'b' : 'd';
    } else {
        type = rtr ? 'r' : 't';
    }
    if (ext) {
        type = (char)(type - 'a' + 'A');
    }

    *p++ = (char)('1' + ch);
    *p++ = type;
    if (ext) {
        p += put_hex(p, f->id & FRAME_EXT_ID_MAX, 8u);
    } else {
        p += put_hex(p, f->id & FRAME_STD_ID_MAX, 3u);
    }
    p += put_hex(p, frame_len_to_dlc(len), 1u);
    if (!rtr) {                                   /* remote frames carry no data */
        for (uint8_t i = 0u; i < len; i++) {
            p += put_hex(p, f->data[i], 2u);
        }
    }
    p += put_hex(p, f->time_us, 8u);
    if ((f->flags & FRAME_FLAG_ESI) != 0u) {
        *p++ = 'E';
    }
    *p++ = '\r';
    *p++ = '\n';
    return (uint32_t)(p - buf);
}

uint32_t protocol_format_ok(char *buf)
{
    buf[0] = '\r';
    buf[1] = '\n';
    return 2u;
}

uint32_t protocol_format_error(char *buf, proto_err_t err)
{
    static const char *const reason[] = {
        [PERR_NONE]        = "UNKNOWN",   /* should never be sent */
        [PERR_SYNTAX]      = "SYNTAX",
        [PERR_UNKNOWN]     = "UNKNOWN",
        [PERR_BAD_CH]      = "BAD_CH",
        [PERR_BAD_LEN]     = "BAD_LEN",
        [PERR_BAD_ID]      = "BAD_ID",
        [PERR_OPEN]        = "OPEN",
        [PERR_CLOSED]      = "CLOSED",
        [PERR_SILENT]      = "SILENT",
        [PERR_UNSUPPORTED] = "UNSUPPORTED",
        [PERR_TX_FULL]     = "TX_FULL",
        [PERR_HW_FAIL]     = "HW_FAIL",
        [PERR_BUSY]        = "BUSY",
    };
    char *p = buf;
    *p++ = '\a';
    p += put_str(p, ((uint32_t)err <= (uint32_t)PERR_BUSY) ? reason[err] : "UNKNOWN");
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

uint32_t protocol_format_version(char *buf, const char *fw)
{
    char *p = buf;
    *p++ = 'V';
    p += put_str(p, fw);
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

/* # INFO name=CAN-USB-Interface fw=0.1.0 ch=2 */
uint32_t protocol_format_info(char *buf, const char *name, const char *fw, uint8_t num_ch)
{
    char *p = buf;
    p += put_str(p, "# INFO name=");
    p += put_str(p, name);
    p += put_str(p, " fw=");
    p += put_str(p, fw);
    p += put_str(p, " ch=");
    p += put_dec(p, num_ch);
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

/* # BUS 1 state=WARNING tec=96 rec=0 lec=ACK */
uint32_t protocol_format_bus(char *buf, uint8_t ch, const bus_status_t *st)
{
    static const char *const state_txt[] = {
        [BUS_ACTIVE] = "ACTIVE", [BUS_WARNING] = "WARNING", [BUS_PASSIVE] = "PASSIVE",
        [BUS_OFF] = "BUSOFF", [BUS_CLOSED] = "CLOSED",
    };
    static const char *const lec_txt[] = {
        [LEC_NONE] = "NONE", [LEC_STUFF] = "STUFF", [LEC_FORM] = "FORM", [LEC_ACK] = "ACK",
        [LEC_BIT1] = "BIT1", [LEC_BIT0] = "BIT0", [LEC_CRC] = "CRC",
    };
    char *p = buf;
    p += put_str(p, "# BUS ");
    p += put_dec(p, (uint32_t)ch + 1u);
    p += put_str(p, " state=");
    p += put_str(p, ((uint32_t)st->state <= (uint32_t)BUS_CLOSED) ? state_txt[st->state] : "CLOSED");
    p += put_str(p, " tec=");
    p += put_dec(p, st->tec);
    p += put_str(p, " rec=");
    p += put_dec(p, st->rec);
    p += put_str(p, " lec=");
    p += put_str(p, ((uint32_t)st->lec <= (uint32_t)LEC_CRC) ? lec_txt[st->lec] : "NONE");
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

/* # STAT 1 hw_lost=0 ring_drop=12 tx_full=0 */
uint32_t protocol_format_stats(char *buf, uint8_t ch, uint32_t hw_lost, uint32_t ring_drop,
                               uint32_t tx_full)
{
    char *p = buf;
    p += put_str(p, "# STAT ");
    p += put_dec(p, (uint32_t)ch + 1u);
    p += put_str(p, " hw_lost=");
    p += put_dec(p, hw_lost);
    p += put_str(p, " ring_drop=");
    p += put_dec(p, ring_drop);
    p += put_str(p, " tx_full=");
    p += put_dec(p, tx_full);
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

/* # GEN 1 state=DONE sent=100000 t_start=5000000 t_end=105000280 */
uint32_t protocol_format_gen(char *buf, uint8_t ch, const gen_status_t *st)
{
    static const char *const state_txt[] = {
        [GEN_IDLE] = "IDLE", [GEN_RUNNING] = "RUNNING", [GEN_DONE] = "DONE",
        [GEN_STOPPED] = "STOPPED",
    };
    char *p = buf;
    p += put_str(p, "# GEN ");
    p += put_dec(p, (uint32_t)ch + 1u);
    p += put_str(p, " state=");
    p += put_str(p, ((uint32_t)st->state <= (uint32_t)GEN_STOPPED) ? state_txt[st->state] : "IDLE");
    p += put_str(p, " sent=");
    p += put_dec(p, st->sent);
    p += put_str(p, " t_start=");
    p += put_dec(p, st->t_start);
    p += put_str(p, " t_end=");
    p += put_dec(p, st->t_end);
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

/* ======================================================================= */
/* PC -> board                                                             */
/* ======================================================================= */

/* One hex character -> 0..15, or -1 if it is not hex (both cases accepted). */
static int hex_val(char c)
{
    if ((c >= '0') && (c <= '9')) { return c - '0'; }
    if ((c >= 'A') && (c <= 'F')) { return c - 'A' + 10; }
    if ((c >= 'a') && (c <= 'f')) { return c - 'a' + 10; }
    return -1;
}

/* n hex characters -> number. false if any character is not hex. */
static bool parse_hex(const char *s, uint32_t n, uint32_t *out)
{
    uint32_t v = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        const int h = hex_val(s[i]);
        if (h < 0) {
            return false;
        }
        v = (v << 4) | (uint32_t)h;
    }
    *out = v;
    return true;
}

static void set_error(cmd_t *out, proto_err_t err)
{
    out->type = CMD_ERROR;
    out->err  = err;
}

/* Frame to send: <type><id><dlc><data>  (the channel digit is already read).
 * Checks, in this order: syntax -> ID range -> length. */
static void parse_frame(char type, const char *s, uint32_t n, cmd_t *out)
{
    const bool ext = (type >= 'A') && (type <= 'Z');
    const bool rtr = (type == 'r') || (type == 'R');
    const bool fd  = (type == 'd') || (type == 'D') || (type == 'b') || (type == 'B');
    const bool brs = (type == 'b') || (type == 'B');
    const uint32_t id_len = ext ? 8u : 3u;
    uint32_t id;
    uint32_t dlc;

    if ((n < (id_len + 1u)) || !parse_hex(s, id_len, &id) || !parse_hex(&s[id_len], 1u, &dlc)) {
        set_error(out, PERR_SYNTAX);
        return;
    }
    const char    *data   = &s[id_len + 1u];
    const uint32_t data_n = n - id_len - 1u;
    uint32_t unused;
    for (uint32_t i = 0u; i < data_n; i++) {
        if (!parse_hex(&data[i], 1u, &unused)) {
            set_error(out, PERR_SYNTAX);
            return;
        }
    }
    if (id > (ext ? FRAME_EXT_ID_MAX : FRAME_STD_ID_MAX)) {
        set_error(out, PERR_BAD_ID);
        return;
    }
    if (!fd && (dlc > 8u)) {                    /* classic frames: DLC 0..8 only */
        set_error(out, PERR_BAD_LEN);
        return;
    }
    const uint8_t len = frame_dlc_to_len((uint8_t)dlc);
    if (data_n != (rtr ? 0u : (2u * len))) {    /* data must match the DLC exactly */
        set_error(out, PERR_BAD_LEN);
        return;
    }

    frame_t *f = &out->frame;
    f->time_us = 0u;
    f->id      = id;
    f->len     = len;
    f->flags   = 0u;
    if (ext) { f->flags |= FRAME_FLAG_EXT; }
    if (rtr) { f->flags |= FRAME_FLAG_RTR; }
    if (fd)  { f->flags |= FRAME_FLAG_FD;  }
    if (brs) { f->flags |= FRAME_FLAG_BRS; }
    if (!rtr) {
        for (uint8_t i = 0u; i < len; i++) {
            uint32_t byte;
            (void)parse_hex(&data[2u * i], 2u, &byte);   /* already checked above */
            f->data[i] = (uint8_t)byte;
        }
    }
    out->type = CMD_SEND;
}

/* Generator command, the part after <ch>G (section 9):
 *   (nothing)                          stop
 *   <type><id><dlc><count><rate>       start, count and rate 8 hex each
 * Checks, in this order: syntax -> remote -> ID range -> length. */
static void parse_gen(const char *s, uint32_t n, cmd_t *out)
{
    if (n == 0u) {
        out->type = CMD_GEN_STOP;
        return;
    }

    const char type = s[0];
    const bool ext = (type == 'T') || (type == 'R') || (type == 'D') || (type == 'B');
    const bool std = (type == 't') || (type == 'r') || (type == 'd') || (type == 'b');
    const bool rtr = (type == 'r') || (type == 'R');
    const bool fd  = (type == 'd') || (type == 'D') || (type == 'b') || (type == 'B');
    const bool brs = (type == 'b') || (type == 'B');
    const uint32_t id_len = ext ? 8u : 3u;
    uint32_t id;
    uint32_t dlc;
    uint32_t count;
    uint32_t rate;

    /* Fixed length: type + id + dlc + 8 + 8, every field must be hex. */
    if ((!ext && !std) || (n != (1u + id_len + 1u + 16u)) ||
        !parse_hex(&s[1], id_len, &id) || !parse_hex(&s[1u + id_len], 1u, &dlc) ||
        !parse_hex(&s[2u + id_len], 8u, &count) || !parse_hex(&s[10u + id_len], 8u, &rate)) {
        set_error(out, PERR_SYNTAX);
        return;
    }
    if (rtr) {
        set_error(out, PERR_UNSUPPORTED);       /* remote frames carry no sequence number */
        return;
    }
    if (id > (ext ? FRAME_EXT_ID_MAX : FRAME_STD_ID_MAX)) {
        set_error(out, PERR_BAD_ID);
        return;
    }
    const uint8_t len = frame_dlc_to_len((uint8_t)dlc);
    if ((!fd && (dlc > 8u)) || (len < 4u)) {   /* classic DLC 0..8; room for the 4-byte counter */
        set_error(out, PERR_BAD_LEN);
        return;
    }

    frame_t *f = &out->frame;                   /* header only, gen.c fills the data */
    f->time_us = 0u;
    f->id      = id;
    f->len     = len;
    f->flags   = 0u;
    if (ext) { f->flags |= FRAME_FLAG_EXT; }
    if (fd)  { f->flags |= FRAME_FLAG_FD;  }
    if (brs) { f->flags |= FRAME_FLAG_BRS; }
    out->count = count;
    out->rate  = rate;
    out->type  = CMD_GEN;
}

void protocol_parse_line(const char *s, uint32_t len, cmd_t *out)
{
    out->type  = CMD_ERROR;
    out->err   = PERR_NONE;
    out->ch    = 0u;
    out->value = 0u;
    out->count = 0u;
    out->rate  = 0u;

    if (len == 0u) {
        out->type = CMD_NONE;                   /* empty lines are ignored */
        return;
    }
    if (len > PROTOCOL_MAX_IN_LINE) {
        set_error(out, PERR_SYNTAX);
        return;
    }

    /* Global commands: no channel digit. */
    if ((s[0] == 'V') || (s[0] == 'I')) {
        if (len != 1u) {
            set_error(out, PERR_SYNTAX);
        } else {
            out->type = (s[0] == 'V') ? CMD_VERSION : CMD_INFO;
        }
        return;
    }

    /* Everything else starts with the channel digit. */
    if ((s[0] < '0') || (s[0] > '9')) {
        set_error(out, PERR_UNKNOWN);
        return;
    }
    if ((s[0] < '1') || (s[0] > (char)('0' + PROTOCOL_NUM_CH))) {
        set_error(out, PERR_BAD_CH);
        return;
    }
    out->ch = (uint8_t)(s[0] - '1');
    if (len < 2u) {
        set_error(out, PERR_SYNTAX);            /* only a digit, no command */
        return;
    }

    const char     cmd  = s[1];
    const char    *arg  = &s[2];
    const uint32_t argn = len - 2u;

    switch (cmd) {
    case 'S': case 'Y': case 'M': case 'A':    /* settings: one digit */
        if ((argn != 1u) || (arg[0] < '0') || (arg[0] > '9')) {
            set_error(out, PERR_SYNTAX);
            return;
        }
        out->value = (uint8_t)(arg[0] - '0');
        if (((cmd == 'M') || (cmd == 'A')) && (out->value > 1u)) {
            set_error(out, PERR_SYNTAX);        /* M and A only know 0 and 1 */
            return;
        }
        out->type = (cmd == 'S') ? CMD_BITRATE :
                    (cmd == 'Y') ? CMD_DATA_BITRATE :
                    (cmd == 'M') ? CMD_MODE : CMD_AUTO_RETX;
        return;

    case 'O': case 'C': case 'E':              /* no argument */
        if (argn != 0u) {
            set_error(out, PERR_SYNTAX);
            return;
        }
        out->type = (cmd == 'O') ? CMD_OPEN : (cmd == 'C') ? CMD_CLOSE : CMD_STATUS;
        return;

    case 't': case 'T': case 'r': case 'R':
    case 'd': case 'D': case 'b': case 'B':
        parse_frame(cmd, arg, argn, out);
        return;

    case 'G':                                  /* generator (Nucleo only) */
        parse_gen(arg, argn, out);
        return;

    default:
        set_error(out, PERR_UNKNOWN);
        return;
    }
}
