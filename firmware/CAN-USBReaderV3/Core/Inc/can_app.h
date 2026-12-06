/**
 * can_app.h - Two-channel CAN / CAN FD reader (test firmware)
 *
 * Engineering thesis: "Design and Implementation of a Multi-Channel
 * CAN/CAN FD to USB Interface".
 *
 * The same two files (can_app.c + can_app.h) are used on:
 *   - the NUCLEO-G491RE test board  (output: ST-LINK virtual COM port)
 *   - the CAN-USBReaderV3 PCB       (output: USB virtual COM port, CDC)
 *
 * Pins (identical on both boards):
 *   CAN1 = FDCAN1   RX = PB8   TX = PB9
 *   CAN2 = FDCAN2   RX = PB12  TX = PB13
 *
 * How to use: call can_app_init() once after all MX_..._Init() functions
 * and call can_app_poll() as often as possible inside while(1).
 */
#ifndef CAN_APP_H
#define CAN_APP_H

#include "main.h"

/* ======================= SETTINGS YOU MAY CHANGE ======================= */

/* 1) Which board is this program running on? */
#define CAN_APP_BOARD_NUCLEO      1   /* NUCLEO-G491RE: text goes out through the ST-LINK USB cable (LPUART1) */
#define CAN_APP_BOARD_CUSTOM      2   /* CAN-USBReaderV3 PCB: text goes out through the board's own USB-C (CDC) */

#ifndef CAN_APP_BOARD
#define CAN_APP_BOARD             CAN_APP_BOARD_CUSTOM
#endif

/* 2) Operating mode */
#define CAN_APP_MODE_NORMAL       0   /* Real bus. Receives everything and acknowledges (ACK) frames.            */
#define CAN_APP_MODE_LOOPBACK     1   /* Self-test inside the chip. No transceiver or wires needed.              */
#define CAN_APP_MODE_SILENT       2   /* Listen-only. Never drives the bus (no ACK, no test frames).             */
                                      /* Use SILENT later on a real car/machine bus that you must not disturb.  */
#ifndef CAN_APP_MODE
#define CAN_APP_MODE              CAN_APP_MODE_LOOPBACK
#endif

/* 3) Bit rates. All nodes on one bus must use the same values. */
#define CAN_APP_NOMINAL_BITRATE   500000u    /* classic CAN / CAN FD arbitration phase, bit/s */
#define CAN_APP_DATA_BITRATE      2000000u   /* CAN FD data phase (only used by FD frames with BRS), bit/s */

/* 4) Test transmitter: send one small frame per channel every second.
 *    Useful on the bench (you see it in Cangaroo on the PC).
 *    Set to 0 before connecting to any real vehicle/machine bus! */
#define CAN_APP_SEND_TEST_FRAMES  1

/* 5) Also send a 64-byte CAN FD test frame every second (NORMAL mode only;
 *    LOOPBACK mode always does it). Keep 0 with the SN65HVD230 module -
 *    it is a classic-CAN transceiver rated only up to 1 Mbit/s. */
#define CAN_APP_SEND_FD_TEST      0

/* ======================================================================= */

void can_app_init(void);   /* call once, after MX_FDCAN1_Init()/MX_FDCAN2_Init()       */
void can_app_poll(void);   /* call in the while(1) loop - prints frames, checks status */
void can_app_host_opened(void); /* USB only: called by usbd_cdc_if.c when the PC opens the port */

#endif /* CAN_APP_H */
