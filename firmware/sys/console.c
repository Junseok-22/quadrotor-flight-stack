#include "console.h"

#include <stdbool.h>

#include "bsp.h"
#include "uart.h"
#include "serial.h"

#define TX_SIZE 2048u /* power of two */
#define RX_SIZE 256u
#define LINE_MAX 256u
#define USART2_TX_DMA_IRQ 17u /* DMA1 stream 6 */
#define USART2_IRQ 38u
/* Above configMAX_SYSCALL_INTERRUPT_PRIORITY (5), so the kernel never masks them and
   output drains even inside RTOS critical sections; allowed because the ISRs never call
   the RTOS. */
#define TX_IRQ_PRIORITY 4u
/* Several tasks print: a write masks priorities 6-15 (the kernel's included, so no task
   switch splits a line), and leaves the simulator bridge's receive interrupt (5) running. */
#define WRITE_MASK_PRIORITY 6u

static uint8_t s_tx[TX_SIZE], s_rx[RX_SIZE];
static serial_t s_uart;
static bool s_ready;
static volatile uint32_t s_truncated;

void DMA1_Stream6_IRQHandler(void) { serial_tx_dma_isr(&s_uart); }
void USART2_IRQHandler(void) { serial_usart_isr(&s_uart); }

void console_init(uint32_t baud) {
  uart_init(USART2, bsp_clocks()->pclk1_hz, baud);
  /* RM0090 table 42: USART2_TX = DMA1 stream 6, channel 4. */
  const serial_config_t cfg = {USART2, DMA1, 6u, 4u, USART2_TX_DMA_IRQ, USART2_IRQ, TX_IRQ_PRIORITY,
                               s_tx,   s_rx, TX_SIZE, RX_SIZE, 0, 0, false, WRITE_MASK_PRIORITY};
  serial_init(&s_uart, &cfg);
  s_ready = true;
}

typedef struct {
  char buf[LINE_MAX];
  size_t n;
  bool overflow;
} line_t;

static void append(line_t *l, char c) {
  if (l->n < LINE_MAX) {
    l->buf[l->n++] = c;
  } else {
    l->overflow = true;
  }
}

static void put(char c, void *ctx) {
  line_t *l = (line_t *)ctx;
  if (c == '\n') append(l, '\r');
  append(l, c);
}

static void send(const line_t *l) {
  if (!s_ready) return;
  if (l->overflow) s_truncated = s_truncated + 1u;
  (void)serial_write(&s_uart, l->buf, l->n);
}

int console_printf(const char *fmt, ...) {
  line_t l;
  l.n = 0;
  l.overflow = false;
  va_list ap;
  va_start(ap, fmt);
  const int n = qr_vformat(put, &l, fmt, ap);
  va_end(ap);
  send(&l);
  return n;
}

void console_puts(const char *s) {
  line_t l;
  l.n = 0;
  l.overflow = false;
  while (*s) put(*s++, &l);
  send(&l);
}

void console_flush(void) {
  if (!s_ready) return;
  for (uint32_t i = 0; i < 2000000u && serial_tx_pending(&s_uart) != 0; ++i) {
  }
  uart_flush(USART2);
}

void console_panic(void) {
  if (s_ready) serial_panic(&s_uart);
}

size_t console_read(char *buf, size_t max) { return s_ready ? serial_read(&s_uart, buf, max) : 0; }

void console_get_stats(console_stats_t *st) {
  st->dropped_bytes = s_uart.txq.dropped;
  st->truncated = s_truncated;
  st->tx_errors = s_uart.tx_errors;
  st->rx_overruns = s_uart.rx_overruns;
  st->rx_dropped = s_uart.rxq.dropped;
}
