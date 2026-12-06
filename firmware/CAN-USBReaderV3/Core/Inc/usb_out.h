/**
 * usb_out.h - text going to the PC over USB (CDC virtual COM port).
 *
 * Text is collected in out_buf. usb_out_flush() hands it to USB only when
 * the previous USB transfer is finished, so nothing here ever waits.
 */
#ifndef USB_OUT_H
#define USB_OUT_H

#include <stdbool.h>
#include <stdint.h>

#define USB_OUT_BUF_SIZE 2048u

uint32_t usb_out_free(void);                         /* bytes still free in out_buf             */
bool     usb_out_write(const char *s, uint32_t len); /* false = did not fit, nothing was added  */
void     usb_out_flush(void);                        /* start a USB send if USB is free         */

#endif /* USB_OUT_H */
