#ifndef LPS25HB_H
#define LPS25HB_H
/* ST LPS25HB barometric pressure sensor over I2C.
 *
 * Portable: the driver only sees a write-then-read transfer callback, so it is
 * unit-tested on the host against a fake device and runs unchanged on the STM32F4
 * (bsp_baro_transfer) and in Renode.
 *
 * I2C protocol (datasheet DocID023722 §5.2): the first byte written is the register
 * sub-address; its bit 7 must be set for multi-byte access to auto-increment. One read
 * of STATUS_REG..TEMP_OUT_H returns the new-data flags, the 24-bit pressure (4096 LSB
 * per hPa) and the temperature (480 LSB per degC, offset 42.5 degC). */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  LPS25HB_WHO_AM_I = 0x0F,
  LPS25HB_RES_CONF = 0x10,
  LPS25HB_CTRL_REG1 = 0x20,
  LPS25HB_CTRL_REG2 = 0x21,
  LPS25HB_STATUS_REG = 0x27, /* then PRESS_OUT_XL, _L, _H, TEMP_OUT_L, _H */
};
#define LPS25HB_ID 0xBDu
#define LPS25HB_ADDR_SA0_LOW 0x5Cu
#define LPS25HB_ADDR_SA0_HIGH 0x5Du

/* One I2C transaction: write ntx bytes, then (if nrx > 0) repeated START and read nrx. */
typedef int (*lps25hb_xfer_fn)(void *ctx, uint8_t addr7, const uint8_t *tx, size_t ntx,
                               uint8_t *rx, size_t nrx);

typedef enum {
  LPS25HB_OK = 0,
  LPS25HB_E_BUS,    /* transfer failed or not acknowledged */
  LPS25HB_E_ID,     /* WHO_AM_I mismatch */
  LPS25HB_E_RESET,  /* software reset did not complete */
  LPS25HB_E_VERIFY, /* configuration did not read back */
} lps25hb_err_t;

typedef struct {
  lps25hb_xfer_fn xfer;
  void *ctx;
  uint8_t addr;
  uint32_t reads, errors;
  /* After LPS25HB_E_VERIFY: the register that did not read back, and the two values. */
  uint8_t verify_reg, verify_wrote, verify_read;
} lps25hb_t;

typedef struct {
  float pressure_pa;
  float temp_c;
  int32_t raw_pressure; /* 24-bit, sign-extended */
  int16_t raw_temp;
  bool pressure_new, temp_new; /* STATUS_REG P_DA / T_DA: a new conversion since the last read */
} lps25hb_sample_t;

/* Identify, reset, and run continuously at 25 Hz with block data update and the internal
 * averaging AN4672 recommends for that rate (32 pressure / 16 temperature samples). */
lps25hb_err_t lps25hb_init(lps25hb_t *dev, lps25hb_xfer_fn xfer, void *ctx, uint8_t addr,
                           uint8_t *who_am_i);
lps25hb_err_t lps25hb_read(lps25hb_t *dev, lps25hb_sample_t *out);
lps25hb_err_t lps25hb_read_regs(lps25hb_t *dev, uint8_t reg, uint8_t *data, size_t n);
lps25hb_err_t lps25hb_write_reg(lps25hb_t *dev, uint8_t reg, uint8_t value);
const char *lps25hb_strerror(lps25hb_err_t err);

/* Altitude above the reference pressure p0 [m], ISA troposphere (as the simulator's
 * barometer model): h = 44330.77 (1 - (p / p0)^0.190263). */
float lps25hb_altitude_m(float pressure_pa, float p0_pa);

#ifdef __cplusplus
}
#endif

#endif /* LPS25HB_H */
