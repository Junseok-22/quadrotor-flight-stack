#include "uart.h"

void uart_init(usart_t *u, uint32_t pclk_hz, uint32_t baud) {
  u->CR1 = 0;
  u->BRR = (pclk_hz + baud / 2u) / baud; /* oversampling x16: USARTDIV in 12.4 fixed point */
  u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart_putc(usart_t *u, char c) {
  while ((u->SR & USART_SR_TXE) == 0) {
  }
  u->DR = (uint8_t)c;
}

void uart_write(usart_t *u, const char *s, size_t n) {
  for (size_t i = 0; i < n; ++i) uart_putc(u, s[i]);
}

void uart_flush(usart_t *u) {
  while ((u->SR & USART_SR_TC) == 0) {
  }
}
