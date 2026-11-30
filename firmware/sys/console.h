#ifndef CONSOLE_H
#define CONSOLE_H
/* Text console on the board's debug UART (USART2), printf-style via qr_fmt (no heap).
 * "\n" is sent as "\r\n". Polled and not yet thread-safe: single context only. */
#include <stdint.h>

#include "qr_fmt.h"

void console_init(uint32_t baud);
int console_printf(const char *fmt, ...) QR_FMT_PRINTF(1, 2);
void console_puts(const char *s);
void console_flush(void);

#endif /* CONSOLE_H */
