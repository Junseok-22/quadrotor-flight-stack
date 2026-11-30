/* STM32F4 Discovery pinout: LEDs on PD12-15, user button on PA0 (active high, external
 * pull-down), console on USART2 (PA2 TX / PA3 RX, AF7), IMU on SPI1 (PA5-7, AF5) with
 * chip select on PE3. */
#include "bsp.h"
#include "gpio.h"
#include "spi.h"

#define IMU_CS_PORT GPIOE
#define IMU_CS_PIN 3u
#define IMU_SPI_MAX_HZ 10000000u /* LSM6DSO limit */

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

uint32_t bsp_imu_init(void) {
  /* Latch CS high before the pin becomes an output, so the IMU never sees a glitch. */
  gpio_config(IMU_CS_PORT, IMU_CS_PIN, GPIO_INPUT, GPIO_NOPULL, 0);
  gpio_write(IMU_CS_PORT, IMU_CS_PIN, true);
  gpio_config(IMU_CS_PORT, IMU_CS_PIN, GPIO_OUTPUT, GPIO_NOPULL, 0);
  for (unsigned pin = 5; pin <= 7; ++pin) gpio_config(GPIOA, pin, GPIO_ALTFN, GPIO_NOPULL, 5);
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
  (void)RCC->APB2ENR;
  return spi_init(SPI1, bsp_clocks()->pclk2_hz, IMU_SPI_MAX_HZ, SPI_MODE3);
}

int bsp_imu_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n) {
  (void)ctx;
  gpio_write(IMU_CS_PORT, IMU_CS_PIN, false);
  const int r = spi_transfer(SPI1, tx, rx, n);
  gpio_write(IMU_CS_PORT, IMU_CS_PIN, true);
  return r;
}
