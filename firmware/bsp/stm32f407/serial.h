#ifndef SERIAL_H
#define SERIAL_H
/* Buffered serial port: DMA transmit, interrupt receive, both through ring buffers.
 *
 * TX: serial_write() copies into a ring buffer and returns at once; a DMA stream sends
 * the ring's longest contiguous run straight from the buffer, and its transfer-complete
 * interrupt starts the next one. A full ring refuses whole writes (counted), so callers
 * never block on the line rate.
 * RX: the USART's receive interrupt moves each byte into a second ring; serial_read()
 * drains it. (Circular-mode DMA would suit a fast stream on the silicon, but Renode's DMA
 * model has no circular mode and drops bytes at the wrap; a console needs neither.)
 * serial_panic() stops TX DMA and sends whatever is queued by polling: for fault reports,
 * where interrupts can't be relied on. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ringbuf.h"
#include "stm32f4.h"

/* Called from the USART interrupt after each received byte is queued (optional). */
typedef void (*serial_rx_hook_t)(uint8_t byte, void *ctx);

typedef struct {
  usart_t *usart;
  dma_t *dma;
  unsigned tx_stream, channel;
  ringbuf_t txq, rxq;
  serial_rx_hook_t rx_hook;
  void *rx_hook_ctx;
  volatile uint32_t tx_inflight; /* bytes the TX stream is sending now */
  volatile uint32_t tx_errors, rx_overruns;
  bool panic;
  bool single_producer;
  uint8_t write_mask_priority;
} serial_t;

typedef struct {
  usart_t *usart;
  dma_t *dma;
  unsigned tx_stream, channel;   /* RM0090 table 42 request mapping */
  unsigned tx_dma_irq, usart_irq, irq_priority;
  uint8_t *tx_buf, *rx_buf;
  uint32_t tx_size, rx_size;     /* powers of two */
  serial_rx_hook_t rx_hook;      /* may be NULL */
  void *rx_hook_ctx;
  /* One task writes (e.g. the bridge): the copy into the transmit ring then runs with
     interrupts on, and only starting the DMA is masked. With several writers (the
     console) the whole write is masked, which keeps their lines whole. */
  bool single_producer;
  /* Several writers: each write is made whole by masking interrupts at this priority and
     below (numerically >=, through BASEPRI; it must include the kernel's, so no task
     switch splits a write). Interrupts above it keep running: a 200-byte log line takes
     longer to copy than a byte takes to arrive on the 2 Mbaud bridge. 0: mask all. */
  uint8_t write_mask_priority;
} serial_config_t;

/* The USART must already be configured (uart_init); this adds the buffering. */
void serial_init(serial_t *s, const serial_config_t *cfg);
size_t serial_write(serial_t *s, const void *data, size_t n); /* n or 0 */
size_t serial_read(serial_t *s, void *out, size_t max);
uint32_t serial_tx_pending(const serial_t *s); /* queued or in flight */
void serial_tx_dma_isr(serial_t *s);           /* from the TX stream's IRQ handler */
void serial_usart_isr(serial_t *s);            /* from the USART's IRQ handler */
void serial_panic(serial_t *s);                /* stop DMA, flush by polling */

#endif /* SERIAL_H */
