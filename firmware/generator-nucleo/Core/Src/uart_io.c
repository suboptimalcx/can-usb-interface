/**
 * uart_io.c - non-blocking text input/output over LPUART1.
 *
 * Input:  ring buffer with one writer (UART interrupt) and one reader (main
 *         loop), so no locking is needed.
 * Output: two buffers. The main loop adds text to out_buf while the interrupt
 *         sends tx_buf, which must not change until the transfer is done.
 */
#include "uart_io.h"
#include <string.h>
#include "usart.h"

/* ---- Input ---- */
#define RX_BUF_SIZE 256u    /* must be a power of two */
#define BAD_MARK    0xFFu   /* "something went wrong here"; never part of a valid (ASCII) command */

_Static_assert((RX_BUF_SIZE & (RX_BUF_SIZE - 1u)) == 0u, "RX_BUF_SIZE must be a power of two");

static uint8_t           rx_buf[RX_BUF_SIZE];
static volatile uint32_t rx_head;   /* written only by the interrupt */
static volatile uint32_t rx_tail;   /* written only by the main loop */
static uint8_t           rx_byte;   /* the HAL puts the received byte here */
static bool              rx_lost;   /* interrupt only: a BAD_MARK must be stored before the next byte */

/* Line being put together (main loop only). */
static uint32_t line_len;
static bool     line_bad;

/* ---- Output (main loop only, except that the interrupt reads tx_buf) ---- */
static char     out_buf[UART_IO_OUT_SIZE];
static uint32_t out_len;
static uint8_t  tx_buf[UART_IO_OUT_SIZE];

/* Ask the HAL for the next single byte. If reception is already running, the
 * HAL answers "busy" and nothing changes. */
static void rx_arm(void)
{
    (void)HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1u);
}

void uart_io_init(void)
{
    rx_arm();
}

/* ======================================================================= */
/* Interrupt side                                                          */
/* ======================================================================= */

/* Store one byte. A UART cannot tell the PC to wait, so a byte that finds the
 * ring full is lost. Then a BAD_MARK is stored as soon as there is room again,
 * so the main loop knows that this line is incomplete and does not run it. */
static void rx_store(uint8_t byte)
{
    uint32_t       head = rx_head;
    const uint32_t free = RX_BUF_SIZE - (head - rx_tail);

    if (free < (rx_lost ? 2u : 1u)) {
        rx_lost = true;
        return;
    }
    if (rx_lost) {
        rx_buf[head & (RX_BUF_SIZE - 1u)] = BAD_MARK;
        head++;
        rx_lost = false;
    }
    rx_buf[head & (RX_BUF_SIZE - 1u)] = byte;
    head++;
    __DMB();             /* bytes must be stored before the reader sees the new head */
    rx_head = head;
}

/* Called by the HAL when a byte has arrived. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1) {
        rx_store(rx_byte);
        rx_arm();
    }
}

/* Called by the HAL after a framing or noise error: the byte just stored may
 * be wrong, so mark the line as bad and keep receiving. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1) {
        rx_lost = true;
        rx_arm();
    }
}

/* ======================================================================= */
/* Main loop side                                                          */
/* ======================================================================= */

uart_io_result_t uart_io_getline(char *line, uint32_t max_len, uint32_t *len)
{
    while (rx_tail != rx_head) {
        __DMB();             /* read the byte only after seeing the new head */
        const uint8_t c = rx_buf[rx_tail & (RX_BUF_SIZE - 1u)];
        __DMB();             /* finish reading before the interrupt may reuse the slot */
        rx_tail++;

        if ((c == '\r') || (c == '\n')) {
            const uint32_t n   = line_len;
            const bool     bad = line_bad;
            line_len = 0u;
            line_bad = false;
            if (bad) {
                return UART_IO_BAD;
            }
            if (n == 0u) {
                continue;    /* empty line (or the \n of \r\n): ignore */
            }
            *len = n;
            return UART_IO_LINE;
        }
        if ((c == BAD_MARK) || (line_len >= max_len)) {
            line_bad = true;            /* keep reading until the line ends, then report */
        } else {
            line[line_len++] = (char)c;
        }
    }
    return UART_IO_NONE;
}

uint32_t uart_io_free(void)
{
    return UART_IO_OUT_SIZE - out_len;
}

bool uart_io_write(const char *s, uint32_t len)
{
    if (len > uart_io_free()) {
        return false;
    }
    memcpy(&out_buf[out_len], s, len);
    out_len += len;
    return true;
}

void uart_io_flush(void)
{
    if ((out_len == 0u) || (hlpuart1.gState != HAL_UART_STATE_READY)) {
        return;              /* nothing to send, or the previous transfer is still running */
    }
    memcpy(tx_buf, out_buf, out_len);
    if (HAL_UART_Transmit_IT(&hlpuart1, tx_buf, (uint16_t)out_len) == HAL_OK) {
        out_len = 0u;
    }
}
