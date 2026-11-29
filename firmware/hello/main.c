// Day 0 bare-metal hello: STM32F407, USART2 polled TX (PA2). No HAL.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))
#define RCC_AHB1ENR REG(0x40023830)
#define RCC_APB1ENR REG(0x40023840)
#define GPIOA_MODER REG(0x40020000)
#define GPIOA_AFRL  REG(0x40020020)
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)

static void uart_init(void) {
  RCC_AHB1ENR |= 1u << 0;                                  // GPIOA clock
  RCC_APB1ENR |= 1u << 17;                                 // USART2 clock
  GPIOA_MODER = (GPIOA_MODER & ~(3u << 4)) | (2u << 4);    // PA2 alternate function
  GPIOA_AFRL = (GPIOA_AFRL & ~(0xFu << 8)) | (7u << 8);    // AF7 = USART2
  USART2_BRR = 16000000u / 115200u;                        // HSI 16 MHz
  USART2_CR1 = (1u << 13) | (1u << 3);                     // UE | TE
}

static void uart_puts(const char *s) {
  while (*s) {
    while (!(USART2_SR & (1u << 7))) {}                    // TXE
    USART2_DR = (uint32_t)*s++;
  }
}

int main(void) {
  uart_init();
  uart_puts("hello from stm32f4\r\n");
  for (;;) {}
}

// ---- startup ----
extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void) {
  uint32_t *src = &_etext, *dst = &_sdata;
  while (dst < &_edata) *dst++ = *src++;
  for (dst = &_sbss; dst < &_ebss;) *dst++ = 0;
  main();
  for (;;) {}
}

void Default_Handler(void) { for (;;) {} }

__attribute__((section(".isr_vector"), used))
void (*const vector_table[16])(void) = {
  (void (*)(void))&_estack, Reset_Handler,
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
  0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler,
};
