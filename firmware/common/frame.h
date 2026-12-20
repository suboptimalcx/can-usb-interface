/**
 * frame.h - shared CAN types: one CAN / CAN FD frame, and a channel's bus status.
 *
 * The same frame struct holds classic CAN frames (0..8 data bytes) and
 * CAN FD frames (0..64 data bytes). The flags say which kind it is.
 * No HAL in here, so protocol.c (and PC unit tests) can use it too.
 */
#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

#define FRAME_FLAG_EXT 0x01u   /* 29-bit (extended) identifier, else 11-bit */
#define FRAME_FLAG_RTR 0x02u   /* remote frame: a request, carries no data  */
#define FRAME_FLAG_FD  0x04u   /* CAN FD frame                              */
#define FRAME_FLAG_BRS 0x08u   /* CAN FD with bit-rate switch (fast data)   */
#define FRAME_FLAG_ESI 0x10u   /* sender was error-passive                  */
#define FRAME_FLAG_TX  0x20u   /* frame was sent by us                      */

#define FRAME_MAX_DATA 64u
#define FRAME_STD_ID_MAX 0x7FFu
#define FRAME_EXT_ID_MAX 0x1FFFFFFFu

typedef struct {
    uint32_t time_us;               /* TIM2 time (µs) at the frame's start of frame */
    uint32_t id;                    /* 11-bit or 29-bit identifier                  */
    uint8_t  flags;                 /* FRAME_FLAG_... bits                          */
    uint8_t  len;                   /* number of data bytes, 0..64                  */
    uint8_t  data[FRAME_MAX_DATA];
} frame_t;

/* DLC (length code 0..15) -> number of data bytes. Same code as the FDCAN hardware. */
static inline uint8_t frame_dlc_to_len(uint8_t dlc)
{
    static const uint8_t table[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    return table[dlc & 0x0Fu];
}

/* Number of data bytes -> DLC (lengths between two steps round up). */
static inline uint8_t frame_len_to_dlc(uint8_t len)
{
    if (len <= 8u)  { return len; }
    if (len <= 12u) { return 9u; }
    if (len <= 16u) { return 10u; }
    if (len <= 20u) { return 11u; }
    if (len <= 24u) { return 12u; }
    if (len <= 32u) { return 13u; }
    if (len <= 48u) { return 14u; }
    return 15u;
}

/* ---- Bus status of one channel (for "# BUS" lines) ---- */
typedef enum {
    BUS_ACTIVE = 0,   /* normal                                   */
    BUS_WARNING,      /* an error counter reached 96              */
    BUS_PASSIVE,      /* an error counter reached 128             */
    BUS_OFF,          /* TEC passed 255: controller left the bus  */
    BUS_CLOSED        /* channel not opened                       */
} bus_state_t;

/* Last error code. Numbers are the same as the FDCAN's PSR.LEC field. */
typedef enum {
    LEC_NONE = 0, LEC_STUFF = 1, LEC_FORM = 2, LEC_ACK = 3,
    LEC_BIT1 = 4, LEC_BIT0 = 5, LEC_CRC = 6
} bus_lec_t;

typedef struct {
    bus_state_t state;
    uint8_t     tec;   /* transmit error counter */
    uint8_t     rec;   /* receive error counter  */
    bus_lec_t   lec;   /* last error             */
} bus_status_t;

#endif /* FRAME_H */
