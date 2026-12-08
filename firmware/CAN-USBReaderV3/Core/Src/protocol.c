/**
 * protocol.c - frame -> text line (temporary format, see protocol.h).
 *
 * Small hand-written number printers are used instead of printf(), because
 * this runs for every frame and printf() is slow and large.
 */
#include "protocol.h"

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

uint32_t protocol_format_stats(char *buf, uint8_t ch, uint32_t hw_lost, uint32_t ring_drop)
{
    char *p = buf;

    p += put_str(p, "# STAT ");
    p += put_dec(p, (uint32_t)ch + 1u);
    p += put_str(p, " hw_lost=");
    p += put_dec(p, hw_lost);
    p += put_str(p, " ring_drop=");
    p += put_dec(p, ring_drop);
    p += put_str(p, "\r\n");
    return (uint32_t)(p - buf);
}

uint32_t protocol_format_frame(char *buf, uint8_t ch, const frame_t *f)
{
    char *p = buf;
    const uint8_t len = (f->len <= FRAME_MAX_DATA) ? f->len : FRAME_MAX_DATA;

    p += put_dec(p, f->time_us);
    *p++ = ' ';
    p += put_dec(p, (uint32_t)ch + 1u);
    *p++ = ' ';
    if ((f->flags & FRAME_FLAG_EXT) != 0u) {
        p += put_hex(p, f->id & 0x1FFFFFFFu, 8u);
    } else {
        p += put_hex(p, f->id & 0x7FFu, 3u);
    }
    *p++ = ' ';

    const char *const before_flags = p;
    if ((f->flags & FRAME_FLAG_EXT) != 0u) { *p++ = 'X'; }
    if ((f->flags & FRAME_FLAG_RTR) != 0u) { *p++ = 'R'; }
    if ((f->flags & FRAME_FLAG_FD)  != 0u) { *p++ = 'F'; }
    if ((f->flags & FRAME_FLAG_BRS) != 0u) { *p++ = 'B'; }
    if ((f->flags & FRAME_FLAG_ESI) != 0u) { *p++ = 'E'; }
    if (p == before_flags)                 { *p++ = '-'; }
    *p++ = ' ';

    p += put_dec(p, len);
    if ((f->flags & FRAME_FLAG_RTR) == 0u) {   /* remote frames carry no data */
        *p++ = ' ';
        for (uint8_t i = 0u; i < len; i++) {
            p += put_hex(p, f->data[i], 2u);
        }
    }
    *p++ = '\r';
    *p++ = '\n';
    return (uint32_t)(p - buf);
}
