/**
 * usb_in.h - text coming from the PC over USB (CDC virtual COM port).
 *
 * The USB interrupt drops received bytes into a small byte buffer. The main
 * loop takes them out and puts them together into lines.
 *
 * Flow control: USB only accepts the next packet (64 bytes) when there is
 * room for it. Otherwise the PC is told "wait" (NAK) until the main loop has
 * made room, so no command byte is ever lost.
 */
#ifndef USB_IN_H
#define USB_IN_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    USB_IN_NONE = 0,   /* no complete line yet                         */
    USB_IN_LINE,       /* a complete line is in 'line' (len chars)     */
    USB_IN_TOO_LONG    /* a line was longer than max_len and discarded */
} usb_in_result_t;

/* --- called from the USB driver (usbd_cdc_if.c, interrupt context) --- */
void usb_in_rx(const uint8_t *data, uint32_t len);   /* CDC_Receive_FS                */
void usb_in_usb_reset(void);                         /* CDC_Init_FS: USB (re)connected */
void usb_in_set_dtr(bool dtr);                       /* DTR changed (port open/close)  */

/* --- called from the main loop --- */
void            usb_in_poll(void);                   /* re-arms USB reception if it was paused */
/* Always pass the SAME 'line' buffer (at least max_len bytes): a line that is
 * only half received is kept in it until the rest arrives. No '\0' is added. */
usb_in_result_t usb_in_getline(char *line, uint32_t max_len, uint32_t *len);
bool            usb_in_take_port_opened(void);       /* true once after a PC program opened the port */

#endif /* USB_IN_H */
