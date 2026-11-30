#include "i2c.h"

#include <stdbool.h>

#define I2C_WAIT_LIMIT 20000u /* polls; a byte at 100 kHz is ~90 us */

/* The read-closing steps must not be interrupted (RM0090 §27.3.3). */
static inline uint32_t irq_save(void) {
  uint32_t primask;
  __asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask)::"memory");
  return primask;
}
static inline void irq_restore(uint32_t primask) { __asm volatile("msr primask, %0" ::"r"(primask) : "memory"); }

static int fail(i2c_t *i2c, int err) {
  i2c->CR1 |= I2C_CR1_STOP;
  i2c->SR1 = ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO); /* rc_w0 error flags */
  i2c->CR1 &= ~(I2C_CR1_POS | I2C_CR1_ACK);
  return err;
}

/* Wait for an SR1 event; report a NACK / bus error instead of waiting forever. */
static int wait_sr1(i2c_t *i2c, uint32_t mask) {
  for (uint32_t n = 0; n < I2C_WAIT_LIMIT; ++n) {
    const uint32_t sr = i2c->SR1;
    if (sr & mask) return I2C_OK;
    if (sr & I2C_SR1_AF) return fail(i2c, I2C_E_NACK);
    if (sr & (I2C_SR1_BERR | I2C_SR1_ARLO)) return fail(i2c, I2C_E_BUS);
  }
  return fail(i2c, I2C_E_TIMEOUT);
}

static int start(i2c_t *i2c, uint8_t addr_rw) {
  i2c->CR1 |= I2C_CR1_START;
  int e = wait_sr1(i2c, I2C_SR1_SB);
  if (e != I2C_OK) return e;
  i2c->DR = addr_rw;
  return wait_sr1(i2c, I2C_SR1_ADDR);
}

static void clear_addr(i2c_t *i2c) {
  (void)i2c->SR1;
  (void)i2c->SR2;
}

static int wait_stop_done(i2c_t *i2c) {
  for (uint32_t n = 0; n < I2C_WAIT_LIMIT; ++n) {
    if ((i2c->CR1 & I2C_CR1_STOP) == 0) return I2C_OK;
  }
  return I2C_E_TIMEOUT;
}

void i2c_init(i2c_t *i2c, uint32_t pclk1_hz, uint32_t bus_hz) {
  const uint32_t mhz = pclk1_hz / 1000000u;
  i2c->CR1 = I2C_CR1_SWRST; /* clear any state left by a reset mid-transfer */
  i2c->CR1 = 0;
  i2c->CR2 = mhz;
  if (bus_hz > 100000u) {
    /* Fast mode, duty 2:1: t_low + t_high = 3 * CCR / pclk; rise time <= 300 ns. */
    i2c->CCR = I2C_CCR_FS | (pclk1_hz / (3u * bus_hz));
    i2c->TRISE = mhz * 300u / 1000u + 1u;
  } else {
    i2c->CCR = pclk1_hz / (2u * bus_hz);
    i2c->TRISE = mhz + 1u; /* 1000 ns */
  }
  i2c->CR1 = I2C_CR1_PE;
}

int i2c_write_read(i2c_t *i2c, uint8_t addr7, const uint8_t *tx, size_t ntx, uint8_t *rx,
                   size_t nrx) {
  for (uint32_t n = 0; i2c->SR2 & I2C_SR2_BUSY; ++n) {
    if (n >= I2C_WAIT_LIMIT) return I2C_E_BUS; /* a slave holding the bus */
  }
  int e;
  if (ntx > 0) {
    if ((e = start(i2c, (uint8_t)(addr7 << 1))) != I2C_OK) return e;
    clear_addr(i2c);
    for (size_t k = 0; k < ntx; ++k) {
      if ((e = wait_sr1(i2c, I2C_SR1_TXE)) != I2C_OK) return e;
      i2c->DR = tx[k];
    }
    if ((e = wait_sr1(i2c, I2C_SR1_BTF)) != I2C_OK) return e;
  }
  if (nrx == 0) {
    i2c->CR1 |= I2C_CR1_STOP;
    return wait_stop_done(i2c);
  }

  i2c->CR1 |= I2C_CR1_ACK;
  if ((e = start(i2c, (uint8_t)((addr7 << 1) | 1u))) != I2C_OK) return e;
  if (nrx == 1) {
    i2c->CR1 &= ~I2C_CR1_ACK;
    const uint32_t pm = irq_save();
    clear_addr(i2c);
    i2c->CR1 |= I2C_CR1_STOP;
    irq_restore(pm);
    if ((e = wait_sr1(i2c, I2C_SR1_RXNE)) != I2C_OK) return e;
    rx[0] = (uint8_t)i2c->DR;
  } else if (nrx == 2) {
    i2c->CR1 = (i2c->CR1 | I2C_CR1_POS) & ~I2C_CR1_ACK;
    clear_addr(i2c);
    if ((e = wait_sr1(i2c, I2C_SR1_BTF)) != I2C_OK) return e;
    const uint32_t pm = irq_save();
    i2c->CR1 |= I2C_CR1_STOP;
    rx[0] = (uint8_t)i2c->DR;
    irq_restore(pm);
    rx[1] = (uint8_t)i2c->DR;
    i2c->CR1 &= ~I2C_CR1_POS;
  } else {
    clear_addr(i2c);
    size_t k = 0;
    for (; nrx - k > 3; ++k) {
      if ((e = wait_sr1(i2c, I2C_SR1_RXNE)) != I2C_OK) return e;
      rx[k] = (uint8_t)i2c->DR;
    }
    /* Three left: N-2 in DR, N-1 in the shift register once BTF is set. */
    if ((e = wait_sr1(i2c, I2C_SR1_BTF)) != I2C_OK) return e;
    i2c->CR1 &= ~I2C_CR1_ACK;
    rx[k++] = (uint8_t)i2c->DR;
    if ((e = wait_sr1(i2c, I2C_SR1_BTF)) != I2C_OK) return e;
    const uint32_t pm = irq_save();
    i2c->CR1 |= I2C_CR1_STOP;
    rx[k++] = (uint8_t)i2c->DR;
    irq_restore(pm);
    rx[k] = (uint8_t)i2c->DR;
  }
  return wait_stop_done(i2c);
}
