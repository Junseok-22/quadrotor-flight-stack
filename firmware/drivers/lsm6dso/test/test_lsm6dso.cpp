// LSM6DSO driver against a fake device that implements the SPI protocol of DS12140 §6.2:
// R/W bit + 7-bit address, data bytes, address auto-increment when CTRL3_C.IF_INC is set,
// a read-only WHO_AM_I, and a software reset that clears itself after a few polls.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "lsm6dso.h"

namespace {

class FakeLsm6dso {
 public:
  std::array<uint8_t, 128> reg{};
  std::vector<std::vector<uint8_t>> log;  // tx bytes of every transaction
  int reset_polls = 3;                     // reads of CTRL3_C before SW_RESET clears
  bool reset_hangs = false, bus_fails = false, ignore_ctrl2 = false;
  uint8_t idle_miso = 0xFF;                // what an empty bus reads back

  FakeLsm6dso() { power_on(); }

  void power_on() {
    reg.fill(0);
    reg[LSM6DSO_WHO_AM_I] = LSM6DSO_ID;
    reg[LSM6DSO_CTRL3_C] = 0x04;  // IF_INC set by default
  }

  int transfer(const uint8_t* tx, uint8_t* rx, std::size_t n) {
    if (bus_fails) return -1;
    log.emplace_back(tx, tx + n);
    rx[0] = idle_miso;
    const bool read = (tx[0] & 0x80) != 0;
    uint8_t a = tx[0] & 0x7F;
    for (std::size_t i = 1; i < n; ++i) {
      if (read) {
        rx[i] = reg[a];
        if (a == LSM6DSO_CTRL3_C && (reg[a] & 1) && !reset_hangs && --reset_left_ <= 0) reg[a] &= 0xFE;
      } else {
        rx[i] = idle_miso;
        write(a, tx[i]);
      }
      if (reg[LSM6DSO_CTRL3_C] & 0x04) a = (a + 1) & 0x7F;
    }
    return 0;
  }

  void set_outputs(int16_t temp, std::array<int16_t, 3> g, std::array<int16_t, 3> xl) {
    auto put = [&](int r, int16_t v) {
      reg[r] = static_cast<uint8_t>(v & 0xFF);
      reg[r + 1] = static_cast<uint8_t>((static_cast<uint16_t>(v) >> 8) & 0xFF);
    };
    put(0x20, temp);
    for (int i = 0; i < 3; ++i) {
      put(0x22 + 2 * i, g[i]);
      put(0x28 + 2 * i, xl[i]);
    }
  }

  std::size_t writes() const {
    std::size_t n = 0;
    for (const auto& t : log) n += (t[0] & 0x80) == 0;
    return n;
  }

 private:
  int reset_left_ = 0;

  void write(uint8_t a, uint8_t v) {
    if (a == LSM6DSO_WHO_AM_I) return;  // read-only
    if (a == LSM6DSO_CTRL2_G && ignore_ctrl2) return;
    if (a == LSM6DSO_CTRL3_C && (v & 1)) {
      power_on();
      reg[a] |= 1;  // stays set until the reset completes
      reset_left_ = reset_polls;
      return;
    }
    reg[a] = v;
  }
};

int fake_xfer(void* ctx, const uint8_t* tx, uint8_t* rx, std::size_t n) {
  return static_cast<FakeLsm6dso*>(ctx)->transfer(tx, rx, n);
}

lsm6dso_config_t defaults() {
  lsm6dso_config_t c;
  lsm6dso_config_default(&c);
  return c;
}

constexpr float kDeg2Rad = 0.017453292519943295f;

}  // namespace

TEST(Lsm6dso, InitIdentifiesResetsAndConfigures) {
  FakeLsm6dso fake;
  lsm6dso_t dev;
  const lsm6dso_config_t cfg = defaults();
  uint8_t id = 0;
  ASSERT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, &id), LSM6DSO_OK);
  EXPECT_EQ(id, 0x6C);
  EXPECT_EQ(fake.log.front()[0], 0x80 | LSM6DSO_WHO_AM_I);  // first: read WHO_AM_I
  EXPECT_EQ(fake.reg[LSM6DSO_CTRL1_XL], 0x84);  // 1666 Hz, +-16 g (FS code 01)
  EXPECT_EQ(fake.reg[LSM6DSO_CTRL2_G], 0x8C);   // 1666 Hz, +-2000 dps
  EXPECT_EQ(fake.reg[LSM6DSO_CTRL3_C], 0x44);   // BDU | IF_INC, reset bit clear
  EXPECT_EQ(fake.reg[LSM6DSO_INT1_CTRL], 0x02); // gyro data-ready on INT1
  EXPECT_EQ(dev.errors, 0u);
}

TEST(Lsm6dso, FullScaleEncodingAndSensitivity) {
  // The accelerometer's FS field is not in range order: 2 g = 00, 16 g = 01, 4 g = 10, 8 g = 11.
  const uint8_t accel_code[4] = {0x00, 0x08, 0x0C, 0x04};
  const float accel_mg[4] = {0.061f, 0.122f, 0.244f, 0.488f};
  const float gyro_mdps[4] = {8.75f, 17.5f, 35.0f, 70.0f};
  for (int fs = 0; fs < 4; ++fs) {
    FakeLsm6dso fake;
    lsm6dso_t dev;
    lsm6dso_config_t cfg = defaults();
    cfg.odr = LSM6DSO_ODR_833HZ;
    cfg.accel_fs = static_cast<lsm6dso_accel_fs_t>(fs);
    cfg.gyro_fs = static_cast<lsm6dso_gyro_fs_t>(fs);
    ASSERT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, nullptr), LSM6DSO_OK);
    EXPECT_EQ(fake.reg[LSM6DSO_CTRL1_XL], 0x70 | accel_code[fs]) << fs;
    EXPECT_EQ(fake.reg[LSM6DSO_CTRL2_G], 0x70 | (fs << 2)) << fs;
    EXPECT_FLOAT_EQ(lsm6dso_accel_g_per_lsb(cfg.accel_fs), accel_mg[fs] * 1e-3f);
    EXPECT_FLOAT_EQ(lsm6dso_gyro_dps_per_lsb(cfg.gyro_fs), gyro_mdps[fs] * 1e-3f);
  }
}

TEST(Lsm6dso, WrongOrMissingDeviceIsRejectedBeforeAnyWrite) {
  for (uint8_t id : {uint8_t{0x6A}, uint8_t{0x00}, uint8_t{0xFF}}) {  // LSM6DS3, floating bus
    FakeLsm6dso fake;
    fake.reg[LSM6DSO_WHO_AM_I] = id;
    lsm6dso_t dev;
    const lsm6dso_config_t cfg = defaults();
    uint8_t got = 0;
    EXPECT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, &got), LSM6DSO_E_ID);
    EXPECT_EQ(got, id);
    EXPECT_EQ(fake.writes(), 0u);  // never configure an unknown part
  }
}

TEST(Lsm6dso, ResetThatNeverCompletesTimesOut) {
  FakeLsm6dso fake;
  fake.reset_hangs = true;
  lsm6dso_t dev;
  const lsm6dso_config_t cfg = defaults();
  EXPECT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, nullptr), LSM6DSO_E_RESET);
}

TEST(Lsm6dso, ConfigurationIsVerifiedByReadBack) {
  FakeLsm6dso fake;
  fake.ignore_ctrl2 = true;  // e.g. a write lost on the bus
  lsm6dso_t dev;
  const lsm6dso_config_t cfg = defaults();
  EXPECT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, nullptr), LSM6DSO_E_VERIFY);
}

TEST(Lsm6dso, BusErrorsPropagateAndAreCounted) {
  FakeLsm6dso fake;
  lsm6dso_t dev;
  const lsm6dso_config_t cfg = defaults();
  ASSERT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, nullptr), LSM6DSO_OK);
  fake.bus_fails = true;
  lsm6dso_sample_t s;
  EXPECT_EQ(lsm6dso_read(&dev, &s), LSM6DSO_E_BUS);
  EXPECT_EQ(dev.errors, 1u);
  EXPECT_EQ(dev.reads, 0u);
}

TEST(Lsm6dso, ReadIsOneBurstConvertedToSI) {
  FakeLsm6dso fake;
  lsm6dso_t dev;
  const lsm6dso_config_t cfg = defaults();  // +-2000 dps, +-16 g
  ASSERT_EQ(lsm6dso_init(&dev, fake_xfer, &fake, &cfg, nullptr), LSM6DSO_OK);
  fake.set_outputs(-512, {1429, -1429, 32767}, {2049, -2049, -32768});
  fake.log.clear();

  lsm6dso_sample_t s;
  ASSERT_EQ(lsm6dso_read(&dev, &s), LSM6DSO_OK);
  ASSERT_EQ(fake.log.size(), 1u);
  EXPECT_EQ(fake.log[0].size(), 15u);  // command + 14 data bytes
  EXPECT_EQ(fake.log[0][0], 0x80 | LSM6DSO_OUT_TEMP_L);

  EXPECT_EQ(s.raw_gyro[0], 1429);
  EXPECT_EQ(s.raw_accel[2], -32768);
  EXPECT_NEAR(s.gyro[0], 1429 * 0.070f * kDeg2Rad, 1e-5f);   // ~100 dps
  EXPECT_NEAR(s.gyro[1], -1429 * 0.070f * kDeg2Rad, 1e-5f);
  EXPECT_NEAR(s.gyro[2], 32767 * 0.070f * kDeg2Rad, 1e-3f);  // full scale ~2294 dps
  EXPECT_NEAR(s.accel[0], 2049 * 0.488e-3f * 9.80665f, 1e-4f);  // ~1 g
  EXPECT_NEAR(s.accel[2], -32768 * 0.488e-3f * 9.80665f, 1e-3f);
  EXPECT_FLOAT_EQ(s.temp_c, 23.0f);  // 25 degC - 512/256
  EXPECT_EQ(dev.reads, 1u);
}
