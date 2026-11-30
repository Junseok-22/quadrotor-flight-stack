#ifndef GPIO_H
#define GPIO_H
#include <stdbool.h>

#include "stm32f4.h"

typedef enum { GPIO_INPUT = 0, GPIO_OUTPUT = 1, GPIO_ALTFN = 2, GPIO_ANALOG = 3 } gpio_mode_t;
typedef enum { GPIO_NOPULL = 0, GPIO_PULLUP = 1, GPIO_PULLDOWN = 2 } gpio_pull_t;

/* Enables the port clock and configures one pin (push-pull, high speed). af: 0-15. */
void gpio_config(gpio_t *port, unsigned pin, gpio_mode_t mode, gpio_pull_t pull, unsigned af);

/* Open-drain output stage (I2C). */
static inline void gpio_open_drain(gpio_t *port, unsigned pin, bool on) {
  if (on) port->OTYPER |= 1u << pin;
  else port->OTYPER &= ~(1u << pin);
}

/* BSRR writes are atomic: no read-modify-write race with interrupts. */
static inline void gpio_write(gpio_t *port, unsigned pin, bool high) {
  port->BSRR = high ? (1u << pin) : (1u << (pin + 16u));
}
static inline bool gpio_read(const gpio_t *port, unsigned pin) { return ((port->IDR >> pin) & 1u) != 0; }
static inline void gpio_toggle(gpio_t *port, unsigned pin) {
  gpio_write(port, pin, ((port->ODR >> pin) & 1u) == 0);
}

#endif /* GPIO_H */
