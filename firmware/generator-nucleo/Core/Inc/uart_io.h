/**
 * uart_io.h - text to and from the PC over LPUART1 (the ST-LINK's COM port).
 *
 * Receiving: an interrupt stores every byte in a small ring buffer; the main
 * loop puts them together into lines with uart_io_getline().
 * Sending: text is collected in out_buf; uart_io_flush() starts a transfer
 * only when the previous one is finished. Nothing here ever waits.
 */
#ifndef UART_IO_H
#define UART_IO_H

#include <stdbool.h>
#include <stdint.h>

#define UART_IO_OUT_SIZE 1024u

typedef enum {
    UART_IO_NONE = 0,   /* no complete line yet                               */
    UART_IO_LINE,       /* a complete line is in 'line' (len chars)           */
    UART_IO_BAD         /* line was too long or damaged, and was thrown away  */
} uart_io_result_t;

void             uart_io_init(void);   /* call once, after MX_LPUART1_UART_Init() */

/* Always pass the SAME 'line' buffer (at least max_len bytes): a line that is
 * only half received is kept in it until the rest arrives. No '\0' is added. */
uart_io_result_t uart_io_getline(char *line, uint32_t max_len, uint32_t *len);

uint32_t         uart_io_free(void);                         /* bytes still free in out_buf            */
bool             uart_io_write(const char *s, uint32_t len); /* false = did not fit, nothing was added */
void             uart_io_flush(void);                        /* start a transfer if the UART is free   */

#endif /* UART_IO_H */
