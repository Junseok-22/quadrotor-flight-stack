#include "spi.h"

#define SPI_WAIT_LIMIT 10000u /* polls; a byte at the slowest clock is ~700 polls */

static int wait_set(volatile uint32_t *reg, uint32_t mask) {
  for (uint32_t i = 0; i < SPI_WAIT_LIMIT; ++i) {
    if (*reg & mask) return 0;
  }
  return -1;
}

uint32_t spi_init(spi_t *spi, uint32_t pclk_hz, uint32_t max_hz, spi_mode_t mode) {
  uint32_t br = 0;
  while (br < 7u && (pclk_hz >> (br + 1u)) > max_hz) ++br;
  spi->CR1 = 0;
  /* Master, software slave management (NSS held high internally), 8-bit, MSB first. */
  spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (br << SPI_CR1_BR_Pos) |
             ((uint32_t)mode & 3u); /* CPOL = bit 1, CPHA = bit 0 */
  spi->CR2 = 0;
  spi->CR1 |= SPI_CR1_SPE;
  return pclk_hz >> (br + 1u);
}

int spi_transfer(spi_t *spi, const uint8_t *tx, uint8_t *rx, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    if (wait_set(&spi->SR, SPI_SR_TXE) != 0) return -1;
    spi->DR = tx ? tx[i] : 0u;
    if (wait_set(&spi->SR, SPI_SR_RXNE) != 0) return -1;
    const uint8_t b = (uint8_t)spi->DR;
    if (rx) rx[i] = b;
  }
  /* Last byte fully clocked out before the caller releases chip select. */
  for (uint32_t i = 0; i < SPI_WAIT_LIMIT; ++i) {
    if ((spi->SR & SPI_SR_BSY) == 0) return 0;
  }
  return -1;
}
