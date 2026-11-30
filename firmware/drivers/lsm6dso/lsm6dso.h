#ifndef LSM6DSO_H
#define LSM6DSO_H
/* ST LSM6DSO 6-axis IMU (3-axis gyro + 3-axis accelerometer) over SPI.
 *
 * Portable: the driver only sees a transfer callback that runs one chip-select-framed
 * SPI transaction, so it is unit-tested on the host against a fake device and runs
 * unchanged on the STM32F4 (bsp_imu_transfer) and in Renode.
 *
 * SPI protocol (datasheet DS12140 §6.2): mode 3, first byte = R/W bit (1 = read) and the
 * 7-bit register address, then data; with CTRL3_C.IF_INC set the address auto-increments,
 * so one transaction reads all of temperature, gyro and accelerometer.
 * Output is in the sensor's own axes; mounting rotation to the body frame is the
 * caller's (board) job. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Registers used here (DS12140 §8). */
enum {
  LSM6DSO_INT1_CTRL = 0x0D,
  LSM6DSO_WHO_AM_I = 0x0F,
  LSM6DSO_CTRL1_XL = 0x10,
  LSM6DSO_CTRL2_G = 0x11,
  LSM6DSO_CTRL3_C = 0x12,
  LSM6DSO_STATUS_REG = 0x1E,
  LSM6DSO_OUT_TEMP_L = 0x20, /* then OUTX_L_G .. OUTZ_H_G, OUTX_L_A .. OUTZ_H_A */
};
#define LSM6DSO_ID 0x6Cu

/* Output data rate code (CTRL1_XL / CTRL2_G bits 7:4). */
typedef enum {
  LSM6DSO_ODR_OFF = 0,
  LSM6DSO_ODR_104HZ = 4,
  LSM6DSO_ODR_208HZ = 5,
  LSM6DSO_ODR_416HZ = 6,
  LSM6DSO_ODR_833HZ = 7,
  LSM6DSO_ODR_1666HZ = 8,
  LSM6DSO_ODR_3333HZ = 9,
  LSM6DSO_ODR_6666HZ = 10,
} lsm6dso_odr_t;

typedef enum { LSM6DSO_GYRO_250DPS, LSM6DSO_GYRO_500DPS, LSM6DSO_GYRO_1000DPS, LSM6DSO_GYRO_2000DPS } lsm6dso_gyro_fs_t;
typedef enum { LSM6DSO_ACCEL_2G, LSM6DSO_ACCEL_4G, LSM6DSO_ACCEL_8G, LSM6DSO_ACCEL_16G } lsm6dso_accel_fs_t;

typedef struct {
  lsm6dso_odr_t odr;           /* both sensors */
  lsm6dso_gyro_fs_t gyro_fs;
  lsm6dso_accel_fs_t accel_fs;
  bool drdy_int1;              /* gyro data-ready on INT1 */
} lsm6dso_config_t;

/* One chip-select-framed transfer of n bytes; returns 0 on success. */
typedef int (*lsm6dso_xfer_fn)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n);

typedef enum {
  LSM6DSO_OK = 0,
  LSM6DSO_E_BUS,    /* transfer failed */
  LSM6DSO_E_ID,     /* WHO_AM_I mismatch: absent, wrong part, or bus wiring */
  LSM6DSO_E_RESET,  /* software reset did not complete */
  LSM6DSO_E_VERIFY, /* configuration did not read back */
} lsm6dso_err_t;

typedef struct {
  lsm6dso_xfer_fn xfer;
  void *ctx;
  float gyro_scale;  /* rad/s per LSB */
  float accel_scale; /* m/s^2 per LSB */
  uint32_t reads, errors;
} lsm6dso_t;

typedef struct {
  float gyro[3];  /* [rad/s] */
  float accel[3]; /* [m/s^2] */
  float temp_c;
  int16_t raw_gyro[3], raw_accel[3], raw_temp;
} lsm6dso_sample_t;

/* 1666 Hz, +-2000 dps, +-16 g, gyro data-ready on INT1: a flight-control setup. */
void lsm6dso_config_default(lsm6dso_config_t *cfg);

/* Identify, reset, configure and verify. *who_am_i (if non-NULL) gets the ID byte read. */
lsm6dso_err_t lsm6dso_init(lsm6dso_t *dev, lsm6dso_xfer_fn xfer, void *ctx,
                           const lsm6dso_config_t *cfg, uint8_t *who_am_i);

/* Temperature, gyro and accelerometer in one burst. */
lsm6dso_err_t lsm6dso_read(lsm6dso_t *dev, lsm6dso_sample_t *out);

lsm6dso_err_t lsm6dso_read_regs(lsm6dso_t *dev, uint8_t reg, uint8_t *data, size_t n);
lsm6dso_err_t lsm6dso_write_reg(lsm6dso_t *dev, uint8_t reg, uint8_t value);

/* Sensitivity per LSB, datasheet typical values (DS12140 table 2). */
float lsm6dso_gyro_dps_per_lsb(lsm6dso_gyro_fs_t fs);
float lsm6dso_accel_g_per_lsb(lsm6dso_accel_fs_t fs);
const char *lsm6dso_strerror(lsm6dso_err_t err);

#ifdef __cplusplus
}
#endif

#endif /* LSM6DSO_H */
