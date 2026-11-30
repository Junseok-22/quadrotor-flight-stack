/* STM32F4 Discovery pinout: LEDs on PD12-15, user button on PA0 (active high, external
 * pull-down), console on USART2 (PA2 TX / PA3 RX, AF7). */
#include "bsp.h"
#include "gpio.h"

void bsp_board_init(void) {
  for (unsigned pin = 12; pin <= 15; ++pin) {
    gpio_config(GPIOD, pin, GPIO_OUTPUT, GPIO_NOPULL, 0);
    gpio_write(GPIOD, pin, false);
  }
  gpio_config(GPIOA, 0, GPIO_INPUT, GPIO_NOPULL, 0);
  gpio_config(GPIOA, 2, GPIO_ALTFN, GPIO_NOPULL, 7);
  gpio_config(GPIOA, 3, GPIO_ALTFN, GPIO_PULLUP, 7);
  RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
  (void)RCC->APB1ENR;
}

void bsp_led(bsp_led_t led, bool on) { gpio_write(GPIOD, (unsigned)led, on); }
void bsp_led_toggle(bsp_led_t led) { gpio_toggle(GPIOD, (unsigned)led); }
bool bsp_button(void) { return gpio_read(GPIOA, 0); }
