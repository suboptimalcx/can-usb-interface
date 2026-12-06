/**
 * frame.h - one CAN or CAN FD frame, as stored inside the firmware.
 *
 * The same struct holds classic CAN frames (0..8 data bytes) and
 * CAN FD frames (0..64 data bytes). The flags say which kind it is.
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

typedef struct {
    uint32_t time_us;               /* TIM2 counter (µs) when the frame was read */
    uint32_t id;                    /* 11-bit or 29-bit identifier               */
    uint8_t  flags;                 /* FRAME_FLAG_... bits                       */
    uint8_t  len;                   /* number of data bytes, 0..64               */
    uint8_t  data[FRAME_MAX_DATA];} frame_t;

#endif /* FRAME_H */
