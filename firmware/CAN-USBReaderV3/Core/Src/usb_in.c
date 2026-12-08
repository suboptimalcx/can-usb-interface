/**
 * usb_in.c - received USB bytes -> lines, with flow control.
 *
 * Byte buffer: one writer (USB interrupt) and one reader (main loop), same
 * idea as ringbuf.c, so no locking is needed for the bytes themselves.
 */
#include "usb_in.h"
#include "main.h"          /* __DMB(), NVIC */
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;   /* created by CubeMX in usb_device.c */

#define RX_BUF_SIZE 512u                             /* must be a power of two */
#define USB_PACKET  CDC_DATA_FS_MAX_PACKET_SIZE      /* 64 bytes: one USB packet */

_Static_assert((RX_BUF_SIZE & (RX_BUF_SIZE - 1u)) == 0u, "RX_BUF_SIZE must be a power of two");

static uint8_t           rx_buf[RX_BUF_SIZE];
static volatile uint32_t rx_head;      /* written only by the USB interrupt */
static volatile uint32_t rx_tail;      /* written only by the main loop     */
static volatile bool     rx_paused;    /* USB reception not re-armed: waiting for room */

static volatile bool     dtr_on;
static volatile bool     port_opened;  /* set on DTR 0 -> 1, cleared by the main loop */

/* Line being put together (main loop only). */
static uint32_t line_len;
static bool     line_overflow;

static uint32_t rx_free(void)
{
    return RX_BUF_SIZE - (rx_head - rx_tail);
}

/* ---------------- USB interrupt side ---------------- */

void usb_in_rx(const uint8_t *data, uint32_t len)
{
    uint32_t head = rx_head;
    for (uint32_t i = 0u; (i < len) && ((head - rx_tail) < RX_BUF_SIZE); i++) {
        rx_buf[head & (RX_BUF_SIZE - 1u)] = data[i];
        head++;
    }
    __DMB();                 /* bytes must be stored before the reader sees the new head */
    rx_head = head;

    /* Accept the next packet only if it surely fits. Otherwise stay paused:
     * the PC waits, and usb_in_poll() re-arms once the main loop made room. */
    if (rx_free() >= USB_PACKET) {
        (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    } else {
        rx_paused = true;
    }
}

void usb_in_usb_reset(void)
{
    /* After a USB (re)connect the USB library arms reception by itself. */
    rx_paused = false;
    dtr_on    = false;
}

void usb_in_set_dtr(bool dtr)
{
    if (dtr && !dtr_on) {
        port_opened = true;   /* a PC program just opened the port */
    }
    dtr_on = dtr;
}

/* ---------------- main loop side ---------------- */

void usb_in_poll(void)
{
    if (rx_paused && (rx_free() >= USB_PACKET)) {
        /* Block the USB interrupt for a moment, so it cannot run in the
         * middle of re-arming the endpoint. */
        HAL_NVIC_DisableIRQ(USB_LP_IRQn);
        if (rx_paused) {
            rx_paused = false;
            (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
        }
        HAL_NVIC_EnableIRQ(USB_LP_IRQn);
    }
}

usb_in_result_t usb_in_getline(char *line, uint32_t max_len, uint32_t *len)
{
    while (rx_tail != rx_head) {
        const char c = (char)rx_buf[rx_tail & (RX_BUF_SIZE - 1u)];
        __DMB();             /* finish reading before the writer may reuse the slot */
        rx_tail++;

        if ((c == '\r') || (c == '\n')) {
            if (line_overflow) {
                line_overflow = false;
                line_len = 0u;
                return USB_IN_TOO_LONG;
            }
            if (line_len == 0u) {
                continue;    /* empty line (or the \n of \r\n): ignore */
            }
            *len = line_len;
            line_len = 0u;
            return USB_IN_LINE;
        }
        if (line_len < max_len) {
            line[line_len++] = c;
        } else {
            line_overflow = true;   /* keep reading until the line ends, then report */
        }
    }
    return USB_IN_NONE;
}

bool usb_in_take_port_opened(void)
{
    if (!port_opened) {
        return false;
    }
    port_opened = false;
    return true;
}
