#ifndef SPI_H
#define SPI_H
/* Polled SPI master (8-bit frames). Chip select is the caller's (a GPIO), so one bus
 * can serve several devices. DMA comes later, if the IMU read cost calls for it. */
#include <stddef.h>
#include <stdint.h>

#include "stm32f4.h"

typedef enum { SPI_MODE0 = 0, SPI_MODE1 = 1, SPI_MODE2 = 2, SPI_MODE3 = 3 } spi_mode_t;

/* Clock = pclk / 2^(br + 1), br 0..7; the fastest setting not above max_hz is chosen.
 * Returns the actual clock [Hz]. */
uint32_t spi_init(spi_t *spi, uint32_t pclk_hz, uint32_t max_hz, spi_mode_t mode);

/* Full-duplex transfer of n bytes; tx or rx may be NULL (send 0x00 / discard).
 * Returns 0, or -1 if the peripheral stopped responding (bounded waits). */
int spi_transfer(spi_t *spi, const uint8_t *tx, uint8_t *rx, size_t n);

#endif /* SPI_H */
