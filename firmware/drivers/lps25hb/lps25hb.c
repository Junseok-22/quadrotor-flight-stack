#include "lps25hb.h"

#include <math.h>
#include <string.h>

#define AUTO_INC 0x80u
#define RESET_POLLS 100u
#define CTRL1_PD (1u << 7)      /* active mode */
#define CTRL1_ODR_25HZ (4u << 4)
#define CTRL1_BDU (1u << 2)
#define CTRL2_SWRESET (1u << 2) /* self-clearing */
#define RES_CONF_AVGT16_AVGP32 0x05u
#define STATUS_P_DA (1u << 1)
#define STATUS_T_DA (1u << 0)

const char *lps25hb_strerror(lps25hb_err_t err) {
  switch (err) {
    case LPS25HB_OK: return "ok";
    case LPS25HB_E_BUS: return "bus error / no acknowledge";
    case LPS25HB_E_ID: return "wrong WHO_AM_I";
    case LPS25HB_E_RESET: return "reset timeout";
    case LPS25HB_E_VERIFY: return "config readback mismatch";
  }
  return "?";
}

lps25hb_err_t lps25hb_read_regs(lps25hb_t *dev, uint8_t reg, uint8_t *data, size_t n) {
  const uint8_t sub = (uint8_t)(n > 1 ? (reg | AUTO_INC) : reg);
  if (dev->xfer(dev->ctx, dev->addr, &sub, 1, data, n) != 0) {
    ++dev->errors;
    return LPS25HB_E_BUS;
  }
  return LPS25HB_OK;
}

lps25hb_err_t lps25hb_write_reg(lps25hb_t *dev, uint8_t reg, uint8_t value) {
  const uint8_t tx[2] = {reg, value};
  if (dev->xfer(dev->ctx, dev->addr, tx, 2, 0, 0) != 0) {
    ++dev->errors;
    return LPS25HB_E_BUS;
  }
  return LPS25HB_OK;
}

lps25hb_err_t lps25hb_init(lps25hb_t *dev, lps25hb_xfer_fn xfer, void *ctx, uint8_t addr,
                           uint8_t *who_am_i) {
  memset(dev, 0, sizeof *dev);
  dev->xfer = xfer;
  dev->ctx = ctx;
  dev->addr = addr;

  uint8_t id = 0;
  lps25hb_err_t e = lps25hb_read_regs(dev, LPS25HB_WHO_AM_I, &id, 1);
  if (who_am_i) *who_am_i = id;
  if (e != LPS25HB_OK) return e;
  if (id != LPS25HB_ID) return LPS25HB_E_ID;

  if ((e = lps25hb_write_reg(dev, LPS25HB_CTRL_REG2, CTRL2_SWRESET)) != LPS25HB_OK) return e;
  uint8_t c2 = CTRL2_SWRESET;
  for (unsigned i = 0; i < RESET_POLLS && (c2 & CTRL2_SWRESET); ++i) {
    if ((e = lps25hb_read_regs(dev, LPS25HB_CTRL_REG2, &c2, 1)) != LPS25HB_OK) return e;
  }
  if (c2 & CTRL2_SWRESET) return LPS25HB_E_RESET;

  const uint8_t want[2][2] = {
      {LPS25HB_RES_CONF, RES_CONF_AVGT16_AVGP32},
      {LPS25HB_CTRL_REG1, CTRL1_PD | CTRL1_ODR_25HZ | CTRL1_BDU},
  };
  for (unsigned i = 0; i < 2; ++i) {
    if ((e = lps25hb_write_reg(dev, want[i][0], want[i][1])) != LPS25HB_OK) return e;
  }
  for (unsigned i = 0; i < 2; ++i) {
    uint8_t got = 0;
    if ((e = lps25hb_read_regs(dev, want[i][0], &got, 1)) != LPS25HB_OK) return e;
    if (got != want[i][1]) {
      dev->verify_reg = want[i][0];
      dev->verify_wrote = want[i][1];
      dev->verify_read = got;
      return LPS25HB_E_VERIFY;
    }
  }
  return LPS25HB_OK;
}

lps25hb_err_t lps25hb_read(lps25hb_t *dev, lps25hb_sample_t *out) {
  uint8_t b[6];
  const lps25hb_err_t e = lps25hb_read_regs(dev, LPS25HB_STATUS_REG, b, sizeof b);
  if (e != LPS25HB_OK) return e;
  out->pressure_new = (b[0] & STATUS_P_DA) != 0;
  out->temp_new = (b[0] & STATUS_T_DA) != 0;
  const uint32_t p24 = (uint32_t)b[1] | ((uint32_t)b[2] << 8) | ((uint32_t)b[3] << 16);
  out->raw_pressure = (int32_t)(p24 ^ 0x800000u) - 0x800000; /* sign-extend 24 bits */
  out->raw_temp = (int16_t)(uint16_t)((unsigned)b[4] | ((unsigned)b[5] << 8));
  out->pressure_pa = (float)out->raw_pressure * (100.0f / 4096.0f);
  out->temp_c = 42.5f + (float)out->raw_temp / 480.0f;
  ++dev->reads;
  return LPS25HB_OK;
}

float lps25hb_altitude_m(float pressure_pa, float p0_pa) {
  return 44330.77f * (1.0f - powf(pressure_pa / p0_pa, 0.190263f));
}
