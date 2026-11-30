#ifndef I2C_H
#define I2C_H
/* Polled I2C master for the STM32F4's I2C peripheral (RM0090 §27), 7-bit addresses.
 * Reads follow the reference manual's closing sequences for 1, 2 and N > 2 bytes (the
 * ACK/POS/STOP timing this peripheral needs); every wait is bounded, and a NACK, bus
 * error, arbitration loss or timeout ends the transfer with a STOP and an error code. */
#include <stddef.h>
#include <stdint.h>

#include "stm32f4.h"

enum { I2C_OK = 0, I2C_E_NACK = -1, I2C_E_BUS = -2, I2C_E_TIMEOUT = -3 };

/* Standard (100 kHz) or fast (400 kHz) mode from the APB1 clock. */
void i2c_init(i2c_t *i2c, uint32_t pclk1_hz, uint32_t bus_hz);

/* Write ntx bytes, then (if nrx > 0) repeated START and read nrx bytes. ntx may be 0 for
 * a plain read. Returns I2C_OK or a negative I2C_E_* code. */
int i2c_write_read(i2c_t *i2c, uint8_t addr7, const uint8_t *tx, size_t ntx, uint8_t *rx,
                   size_t nrx);

#endif /* I2C_H */
