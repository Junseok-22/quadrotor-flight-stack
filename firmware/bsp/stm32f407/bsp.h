#ifndef BSP_H
#define BSP_H
/* Board support for the STM32F407 flight controller (STM32F4 Discovery pinout). */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- Clocks (clock.c) ---- */
typedef struct {
  uint32_t sysclk_hz, hclk_hz, pclk1_hz, pclk2_hz;
  bool pll; /* false: HSE or PLL failed to start, still on the 16 MHz HSI */
} bsp_clocks_t;

void bsp_clock_init(void); /* HSE 8 MHz -> PLL 168 MHz; called from Reset_Handler */
const bsp_clocks_t *bsp_clocks(void);
const char *bsp_reset_cause(void); /* decoded from RCC_CSR at boot */

/* ---- Faults (startup.c) ---- */
typedef struct {
  uint32_t exception; /* active exception number (3 = HardFault, >= 16: IRQ n - 16) */
  uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr; /* stacked frame */
  uint32_t exc_return;
  uint32_t cfsr, hfsr, mmfar, bfar; /* SCB fault status at entry */
} bsp_fault_info_t;

/* Called for any fault or unhandled interrupt. Weak default spins; the system layer
 * overrides it to report over the console. Must not return. */
void bsp_fault_handler(const bsp_fault_info_t *info);

/* ---- Board (board.c) ---- */
typedef enum { LED_GREEN = 12, LED_ORANGE = 13, LED_RED = 14, LED_BLUE = 15 } bsp_led_t;

void bsp_board_init(void); /* LEDs, user button, console UART pins and clock */
void bsp_led(bsp_led_t led, bool on);
void bsp_led_toggle(bsp_led_t led);
bool bsp_button(void); /* user button (PA0), true while pressed */

/* IMU on SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI; chip select PE3), the STM32F4 Discovery's
 * motion-sensor wiring. bsp_imu_init() sets up the bus (mode 3, <= 10 MHz) and returns
 * the actual SPI clock. bsp_imu_transfer() is one chip-select-framed transaction, with
 * the signature the sensor drivers take (ctx unused). */
uint32_t bsp_imu_init(void);
int bsp_imu_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n);

/* Barometer on I2C1 (PB6 SCL, PB9 SDA, AF4, open drain), the Discovery's I2C1 pins.
 * bsp_baro_init() first frees a bus a slave may still be holding (SDA low after a reset
 * mid-transfer: up to nine SCL pulses), then starts I2C1 at 400 kHz; returns the bus
 * clock. bsp_baro_transfer() has the signature the I2C sensor drivers take. */
uint32_t bsp_baro_init(void);

/* Simulator bridge link on USART3 (PB10 TX, PB11 RX, AF7): pins and clock. */
void bsp_bridge_uart_init(void);
int bsp_baro_transfer(void *ctx, uint8_t addr7, const uint8_t *tx, size_t ntx, uint8_t *rx,
                      size_t nrx);

#endif /* BSP_H */
