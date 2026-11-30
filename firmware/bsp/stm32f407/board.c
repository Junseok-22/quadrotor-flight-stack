/* STM32F4 Discovery pinout: LEDs on PD12-15, user button on PA0 (active high, external
 * pull-down), console on USART2 (PA2 TX / PA3 RX, AF7), IMU on SPI1 (PA5-7, AF5) with
 * chip select on PE3. */
#include "bsp.h"
#include "gpio.h"
#include "i2c.h"
#include "spi.h"
#include "systime.h"

#define IMU_CS_PORT GPIOE
#define IMU_CS_PIN 3u
#define IMU_SPI_MAX_HZ 10000000u /* LSM6DSO limit */
#define BARO_SCL 6u               /* PB6 */
#define BARO_SDA 9u               /* PB9 */
#define BARO_I2C_HZ 400000u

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

static void delay_cycles(uint32_t n) {
  const uint32_t t0 = systime_cycles();
  while (systime_cycles() - t0 < n) {
  }
}

uint32_t bsp_baro_init(void) {
  /* Bus recovery: with SCL driven as an open-drain GPIO, clock until the slave lets go
     of SDA (it finishes the byte it was sending), then make a STOP. */
  gpio_config(GPIOB, BARO_SDA, GPIO_INPUT, GPIO_PULLUP, 0);
  gpio_write(GPIOB, BARO_SCL, true);
  gpio_config(GPIOB, BARO_SCL, GPIO_OUTPUT, GPIO_PULLUP, 0);
  gpio_open_drain(GPIOB, BARO_SCL, true);
  const uint32_t half = bsp_clocks()->hclk_hz / (2u * 100000u); /* 100 kHz */
  for (int i = 0; i < 9 && !gpio_read(GPIOB, BARO_SDA); ++i) {
    gpio_write(GPIOB, BARO_SCL, false);
    delay_cycles(half);
    gpio_write(GPIOB, BARO_SCL, true);
    delay_cycles(half);
  }

  for (unsigned pin = BARO_SCL; pin <= BARO_SDA; pin += BARO_SDA - BARO_SCL) {
    gpio_config(GPIOB, pin, GPIO_ALTFN, GPIO_PULLUP, 4);
    gpio_open_drain(GPIOB, pin, true);
  }
  RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
  (void)RCC->APB1ENR;
  i2c_init(I2C1, bsp_clocks()->pclk1_hz, BARO_I2C_HZ);
  return BARO_I2C_HZ;
}

int bsp_baro_transfer(void *ctx, uint8_t addr7, const uint8_t *tx, size_t ntx, uint8_t *rx,
                      size_t nrx) {
  (void)ctx;
  return i2c_write_read(I2C1, addr7, tx, ntx, rx, nrx);
}

void bsp_bridge_uart_init(void) {
  gpio_config(GPIOB, 10, GPIO_ALTFN, GPIO_NOPULL, 7);
  gpio_config(GPIOB, 11, GPIO_ALTFN, GPIO_PULLUP, 7);
  RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
  (void)RCC->APB1ENR;
}
