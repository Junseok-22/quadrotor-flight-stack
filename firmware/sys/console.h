#ifndef CONSOLE_H
#define CONSOLE_H
/* Text console on the board's debug UART (USART2), printf-style via qr_fmt (no heap).
 *
 * Output is non-blocking: each call formats into a stack buffer (up to 256 characters,
 * "\n" sent as "\r\n") and queues the whole line on a DMA-driven ring (serial.h); a full
 * ring drops the line and counts it, and a line is never interleaved with another. Safe
 * from any task or from interrupts: the queueing is a short interrupts-off copy. Input
 * arrives through an interrupt-fed ring.
 * After console_panic() everything is sent by polling (fault and assert reports). */
#include <stddef.h>
#include <stdint.h>

#include "qr_fmt.h"

typedef struct {
  uint32_t dropped_bytes; /* refused because the TX ring was full */
  uint32_t truncated;     /* lines longer than the format buffer */
  uint32_t tx_errors;     /* DMA transfer errors */
  uint32_t rx_overruns;   /* bytes the USART lost before the interrupt read them */
  uint32_t rx_dropped;    /* bytes refused because the RX ring was full */
} console_stats_t;

void console_init(uint32_t baud);
int console_printf(const char *fmt, ...) QR_FMT_PRINTF(1, 2);
void console_puts(const char *s);
void console_flush(void);   /* wait (bounded) until everything queued has been sent */
void console_panic(void);   /* switch to polled output, flushing what is queued first */
size_t console_read(char *buf, size_t max); /* non-blocking */
void console_get_stats(console_stats_t *s);

#endif /* CONSOLE_H */
