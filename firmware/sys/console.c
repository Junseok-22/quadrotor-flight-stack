#include "console.h"

#include <stdbool.h>

#include "bsp.h"
#include "uart.h"

static bool s_ready;

void console_init(uint32_t baud) {
  uart_init(USART2, bsp_clocks()->pclk1_hz, baud);
  s_ready = true;
}

static void put(char c, void *ctx) {
  (void)ctx;
  if (!s_ready) return;
  if (c == '\n') uart_putc(USART2, '\r');
  uart_putc(USART2, c);
}

int console_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  const int n = qr_vformat(put, 0, fmt, ap);
  va_end(ap);
  return n;
}

void console_puts(const char *s) {
  while (*s) put(*s++, 0);
}

void console_flush(void) {
  if (s_ready) uart_flush(USART2);
}
