#include "lsm6dso.h"

#include <string.h>

#define READ_BIT 0x80u
#define MAX_BURST 16u
#define RESET_POLLS 100u

/* CTRL3_C */
#define CTRL3_BDU (1u << 6)    /* block data update: no torn high/low bytes */
#define CTRL3_IF_INC (1u << 2) /* address auto-increment */
#define CTRL3_SW_RESET (1u << 0)
/* INT1_CTRL */
#define INT1_DRDY_G (1u << 1)

#define DEG2RAD 0.017453292519943295f
#define G0 9.80665f

void lsm6dso_config_default(lsm6dso_config_t *cfg) {
  cfg->odr = LSM6DSO_ODR_1666HZ;
  cfg->gyro_fs = LSM6DSO_GYRO_2000DPS;
  cfg->accel_fs = LSM6DSO_ACCEL_16G;
  cfg->drdy_int1 = true;
}

float lsm6dso_gyro_dps_per_lsb(lsm6dso_gyro_fs_t fs) {
  static const float k[4] = {8.75e-3f, 17.5e-3f, 35e-3f, 70e-3f};
  return k[fs & 3];
}

float lsm6dso_accel_g_per_lsb(lsm6dso_accel_fs_t fs) {
  static const float k[4] = {0.061e-3f, 0.122e-3f, 0.244e-3f, 0.488e-3f};
  return k[fs & 3];
}

/* Full-scale codes: the register encoding is not in range order for the accelerometer. */
static uint8_t gyro_fs_bits(lsm6dso_gyro_fs_t fs) { return (uint8_t)((fs & 3u) << 2); }
static uint8_t accel_fs_bits(lsm6dso_accel_fs_t fs) {
  static const uint8_t code[4] = {0u, 2u, 3u, 1u}; /* 2 g, 4 g, 8 g, 16 g */
  return (uint8_t)(code[fs & 3u] << 2);
}

const char *lsm6dso_strerror(lsm6dso_err_t err) {
  switch (err) {
    case LSM6DSO_OK: return "ok";
    case LSM6DSO_E_BUS: return "bus error";
    case LSM6DSO_E_ID: return "wrong WHO_AM_I";
    case LSM6DSO_E_RESET: return "reset timeout";
    case LSM6DSO_E_VERIFY: return "config readback mismatch";
  }
  return "?";
}

lsm6dso_err_t lsm6dso_read_regs(lsm6dso_t *dev, uint8_t reg, uint8_t *data, size_t n) {
  uint8_t tx[1 + MAX_BURST] = {0}, rx[1 + MAX_BURST];
  if (n == 0 || n > MAX_BURST) return LSM6DSO_E_BUS;
  tx[0] = (uint8_t)(READ_BIT | (reg & 0x7Fu));
  if (dev->xfer(dev->ctx, tx, rx, n + 1u) != 0) {
    ++dev->errors;
    return LSM6DSO_E_BUS;
  }
  memcpy(data, rx + 1, n);
  return LSM6DSO_OK;
}

lsm6dso_err_t lsm6dso_write_reg(lsm6dso_t *dev, uint8_t reg, uint8_t value) {
  const uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), value};
  uint8_t rx[2];
  if (dev->xfer(dev->ctx, tx, rx, 2) != 0) {
    ++dev->errors;
    return LSM6DSO_E_BUS;
  }
  return LSM6DSO_OK;
}

lsm6dso_err_t lsm6dso_init(lsm6dso_t *dev, lsm6dso_xfer_fn xfer, void *ctx,
                           const lsm6dso_config_t *cfg, uint8_t *who_am_i) {
  memset(dev, 0, sizeof *dev);
  dev->xfer = xfer;
  dev->ctx = ctx;
  dev->gyro_scale = lsm6dso_gyro_dps_per_lsb(cfg->gyro_fs) * DEG2RAD;
  dev->accel_scale = lsm6dso_accel_g_per_lsb(cfg->accel_fs) * G0;

  uint8_t id = 0;
  lsm6dso_err_t e = lsm6dso_read_regs(dev, LSM6DSO_WHO_AM_I, &id, 1);
  if (who_am_i) *who_am_i = id;
  if (e != LSM6DSO_OK) return e;
  if (id != LSM6DSO_ID) return LSM6DSO_E_ID;

  /* Software reset restores every register; the bit clears itself when done (~50 us). */
  if ((e = lsm6dso_write_reg(dev, LSM6DSO_CTRL3_C, CTRL3_SW_RESET | CTRL3_IF_INC)) != LSM6DSO_OK) return e;
  uint8_t c3 = CTRL3_SW_RESET;
  for (unsigned i = 0; i < RESET_POLLS && (c3 & CTRL3_SW_RESET); ++i) {
    if ((e = lsm6dso_read_regs(dev, LSM6DSO_CTRL3_C, &c3, 1)) != LSM6DSO_OK) return e;
  }
  if (c3 & CTRL3_SW_RESET) return LSM6DSO_E_RESET;

  /* CTRL4_C (I2C_disable) stays at its reset value: the IMU is alone on its SPI bus, so
     its I2C interface never sees traffic meant for another device. */
  const uint8_t want[4][2] = {
      {LSM6DSO_CTRL3_C, CTRL3_BDU | CTRL3_IF_INC},
      {LSM6DSO_CTRL1_XL, (uint8_t)(((unsigned)cfg->odr << 4) | accel_fs_bits(cfg->accel_fs))},
      {LSM6DSO_CTRL2_G, (uint8_t)(((unsigned)cfg->odr << 4) | gyro_fs_bits(cfg->gyro_fs))},
      {LSM6DSO_INT1_CTRL, cfg->drdy_int1 ? INT1_DRDY_G : 0u},
  };
  for (unsigned i = 0; i < 4; ++i) {
    if ((e = lsm6dso_write_reg(dev, want[i][0], want[i][1])) != LSM6DSO_OK) return e;
  }
  for (unsigned i = 0; i < 4; ++i) {
    uint8_t got = 0;
    if ((e = lsm6dso_read_regs(dev, want[i][0], &got, 1)) != LSM6DSO_OK) return e;
    if (got != want[i][1]) return LSM6DSO_E_VERIFY;
  }
  return LSM6DSO_OK;
}

static int16_t le16(const uint8_t *b) { return (int16_t)(uint16_t)((unsigned)b[0] | ((unsigned)b[1] << 8)); }

lsm6dso_err_t lsm6dso_read(lsm6dso_t *dev, lsm6dso_sample_t *out) {
  uint8_t b[14];
  const lsm6dso_err_t e = lsm6dso_read_regs(dev, LSM6DSO_OUT_TEMP_L, b, sizeof b);
  if (e != LSM6DSO_OK) return e;
  out->raw_temp = le16(b);
  for (int i = 0; i < 3; ++i) {
    out->raw_gyro[i] = le16(b + 2 + 2 * i);
    out->raw_accel[i] = le16(b + 8 + 2 * i);
    out->gyro[i] = (float)out->raw_gyro[i] * dev->gyro_scale;
    out->accel[i] = (float)out->raw_accel[i] * dev->accel_scale;
  }
  out->temp_c = 25.0f + (float)out->raw_temp / 256.0f; /* 256 LSB/degC, 0 = 25 degC */
  ++dev->reads;
  return LSM6DSO_OK;
}
