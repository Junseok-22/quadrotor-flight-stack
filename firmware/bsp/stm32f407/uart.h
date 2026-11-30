#ifndef UART_H
#define UART_H
/* Polled USART transmit. (Interrupt / DMA ring buffer comes with the telemetry link.) */
#include <stddef.h>
#include <stdint.h>

#include "stm32f4.h"

void uart_init(usart_t *u, uint32_t pclk_hz, uint32_t baud); /* 8N1, TX + RX */
void uart_putc(usart_t *u, char c);
void uart_write(usart_t *u, const char *s, size_t n);
void uart_flush(usart_t *u); /* wait until the last byte has left the shift register */

#endif /* UART_H */
