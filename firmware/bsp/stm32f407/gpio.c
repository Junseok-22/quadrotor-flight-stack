#include "gpio.h"

void gpio_config(gpio_t *port, unsigned pin, gpio_mode_t mode, gpio_pull_t pull, unsigned af) {
  /* GPIOx clock enable bit = port index (ports are 0x400 apart from GPIOA). */
  RCC->AHB1ENR |= 1u << (((uint32_t)(uintptr_t)port - (uint32_t)(uintptr_t)GPIOA) >> 10);
  (void)RCC->AHB1ENR; /* RM0090 errata: wait for the clock before touching the port */

  const unsigned s2 = 2u * pin;
  port->MODER = (port->MODER & ~(3u << s2)) | ((uint32_t)mode << s2);
  port->PUPDR = (port->PUPDR & ~(3u << s2)) | ((uint32_t)pull << s2);
  port->OSPEEDR |= 3u << s2;
  port->OTYPER &= ~(1u << pin);
  const unsigned s4 = 4u * (pin & 7u);
  port->AFR[pin >> 3] = (port->AFR[pin >> 3] & ~(0xFu << s4)) | ((af & 0xFu) << s4);
}
