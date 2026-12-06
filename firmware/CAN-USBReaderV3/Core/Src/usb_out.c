/**
 * usb_out.c - non-blocking text output over USB CDC.
 *
 * Two buffers ("double buffer"):
 *   out_buf    - the main loop keeps adding text here.
 *   usb_tx_buf - the copy that USB is currently sending. It must not change
 *                until the transfer is done, so we never write into it then.
 */
#include "usb_out.h"
#include <string.h>
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;   /* created by CubeMX in usb_device.c */

static char     out_buf[USB_OUT_BUF_SIZE];
static uint32_t out_len;
static uint8_t  usb_tx_buf[USB_OUT_BUF_SIZE];

uint32_t usb_out_free(void)
{
    return USB_OUT_BUF_SIZE - out_len;
}

bool usb_out_write(const char *s, uint32_t len)
{
    if (len > usb_out_free()) {
        return false;
    }
    memcpy(&out_buf[out_len], s, len);
    out_len += len;
    return true;
}

void usb_out_flush(void)
{
    if (out_len == 0u) {
        return;
    }
    /* pClassData is NULL until the PC has set up the USB device. */
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) || (hcdc == NULL)) {
        return;
    }
    if (hcdc->TxState != 0u) {
        return;   /* previous transfer still running: try again next loop */
    }
    memcpy(usb_tx_buf, out_buf, out_len);
    if (CDC_Transmit_FS(usb_tx_buf, (uint16_t)out_len) == USBD_OK) {
        out_len = 0u;
    }
}
