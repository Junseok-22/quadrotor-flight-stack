// LPS25HB driver against a fake I2C device: it ACKs only its own address, auto-increments
// the register address only when bit 7 of the sub-address is set (as the silicon does),
// has a read-only WHO_AM_I and a SWRESET bit that clears itself after a few polls.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "lps25hb.h"

namespace {

class FakeLps25hb {
 public:
  uint8_t addr = LPS25HB_ADDR_SA0_LOW;
  std::array<uint8_t, 128> reg{};
  std::vector<std::vector<uint8_t>> writes;  // tx bytes of every transaction
  int reset_polls = 2;
  bool reset_hangs = false, nack = false, lose_ctrl1 = false;

  FakeLps25hb() { power_on(); }
  void power_on() {
    reg.fill(0);
    reg[LPS25HB_WHO_AM_I] = LPS25HB_ID;
  }

  int transfer(uint8_t a, const uint8_t* tx, std::size_t ntx, uint8_t* rx, std::size_t nrx) {
    if (nack || a != addr) return -1;  // no ACK
    writes.emplace_back(tx, tx + ntx);
    const bool inc = (tx[0] & 0x80) != 0;
    uint8_t r = tx[0] & 0x7F;
    for (std::size_t i = 1; i < ntx; ++i) {
      write(r, tx[i]);
      if (inc) ++r;
    }
    for (std::size_t i = 0; i < nrx; ++i) {
      rx[i] = reg[r];
      if (r == LPS25HB_CTRL_REG2 && (reg[r] & 0x04) && !reset_hangs && --reset_left_ <= 0) reg[r] &= ~0x04;
      if (inc) ++r;
    }
    return 0;
  }

  void set_output(uint8_t status, int32_t press24, int16_t temp) {
    reg[0x27] = status;
    const uint32_t p = static_cast<uint32_t>(press24) & 0xFFFFFF;
    reg[0x28] = p & 0xFF;
    reg[0x29] = (p >> 8) & 0xFF;
    reg[0x2A] = (p >> 16) & 0xFF;
    reg[0x2B] = static_cast<uint16_t>(temp) & 0xFF;
    reg[0x2C] = static_cast<uint16_t>(temp) >> 8;
  }

 private:
  int reset_left_ = 0;
  void write(uint8_t r, uint8_t v) {
    if (r == LPS25HB_WHO_AM_I) return;
    if (r == LPS25HB_CTRL_REG1 && lose_ctrl1) return;
    if (r == LPS25HB_CTRL_REG2 && (v & 0x04)) {
      power_on();
      reg[r] = 0x04;
      reset_left_ = reset_polls;
      return;
    }
    reg[r] = v;
  }
};

int fake_xfer(void* ctx, uint8_t a, const uint8_t* tx, std::size_t ntx, uint8_t* rx, std::size_t nrx) {
  return static_cast<FakeLps25hb*>(ctx)->transfer(a, tx, ntx, rx, nrx);
}

}  // namespace

TEST(Lps25hb, InitIdentifiesResetsAndConfigures) {
  FakeLps25hb fake;
  lps25hb_t dev;
  uint8_t id = 0;
  ASSERT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, &id), LPS25HB_OK);
  EXPECT_EQ(id, 0xBD);
  EXPECT_EQ(fake.reg[LPS25HB_CTRL_REG1], 0xC4);  // active, 25 Hz, BDU
  EXPECT_EQ(fake.reg[LPS25HB_RES_CONF], 0x05);   // 16 T / 32 P averages
  EXPECT_EQ(fake.reg[LPS25HB_CTRL_REG2] & 0x04, 0);
  EXPECT_EQ(fake.writes.front(), std::vector<uint8_t>{LPS25HB_WHO_AM_I});
}

TEST(Lps25hb, WrongPartIsRejectedBeforeAnyWrite) {
  FakeLps25hb fake;
  fake.reg[LPS25HB_WHO_AM_I] = 0xB1;  // LPS22HB
  lps25hb_t dev;
  uint8_t id = 0;
  EXPECT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, &id), LPS25HB_E_ID);
  EXPECT_EQ(id, 0xB1);
  ASSERT_EQ(fake.writes.size(), 1u);  // the WHO_AM_I sub-address only
}

TEST(Lps25hb, AbsentDeviceIsABusError) {
  FakeLps25hb fake;
  lps25hb_t dev;
  // Configured for SA0 high, the device answers on SA0 low: no acknowledge.
  EXPECT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_HIGH, nullptr), LPS25HB_E_BUS);
  EXPECT_EQ(dev.errors, 1u);
}

TEST(Lps25hb, ResetThatNeverCompletesTimesOut) {
  FakeLps25hb fake;
  fake.reset_hangs = true;
  lps25hb_t dev;
  EXPECT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, nullptr), LPS25HB_E_RESET);
}

TEST(Lps25hb, ConfigurationIsVerifiedByReadBack) {
  FakeLps25hb fake;
  fake.lose_ctrl1 = true;  // a write lost on the bus: the sensor would stay powered down
  lps25hb_t dev;
  EXPECT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, nullptr), LPS25HB_E_VERIFY);
  EXPECT_EQ(dev.verify_reg, LPS25HB_CTRL_REG1);  // reported for the boot log
  EXPECT_EQ(dev.verify_wrote, 0xC4);
  EXPECT_EQ(dev.verify_read, 0x00);
}

TEST(Lps25hb, ReadUsesOneAutoIncrementingBurst) {
  FakeLps25hb fake;
  lps25hb_t dev;
  ASSERT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, nullptr), LPS25HB_OK);
  fake.writes.clear();
  // 1013.25 hPa = 4150272 LSB; 25 degC = (25 - 42.5) * 480 = -8400 LSB.
  fake.set_output(0x03, 4150272, -8400);
  lps25hb_sample_t s;
  ASSERT_EQ(lps25hb_read(&dev, &s), LPS25HB_OK);
  ASSERT_EQ(fake.writes.size(), 1u);
  EXPECT_EQ(fake.writes[0], std::vector<uint8_t>{0x80 | LPS25HB_STATUS_REG});  // auto-increment bit
  EXPECT_TRUE(s.pressure_new);
  EXPECT_TRUE(s.temp_new);
  EXPECT_EQ(s.raw_pressure, 4150272);
  EXPECT_NEAR(s.pressure_pa, 101325.0f, 0.01f);
  EXPECT_FLOAT_EQ(s.temp_c, 25.0f);
}

TEST(Lps25hb, NegativePressureCodesAreSignExtended) {
  // The output is two's complement (it can go negative with the offset registers).
  FakeLps25hb fake;
  lps25hb_t dev;
  ASSERT_EQ(lps25hb_init(&dev, fake_xfer, &fake, LPS25HB_ADDR_SA0_LOW, nullptr), LPS25HB_OK);
  fake.set_output(0x00, -4096, 480);
  lps25hb_sample_t s;
  ASSERT_EQ(lps25hb_read(&dev, &s), LPS25HB_OK);
  EXPECT_EQ(s.raw_pressure, -4096);
  EXPECT_FLOAT_EQ(s.pressure_pa, -100.0f);
  EXPECT_FALSE(s.pressure_new);
  EXPECT_FLOAT_EQ(s.temp_c, 43.5f);
}

TEST(Lps25hb, AltitudeMatchesTheIsaModel) {
  const float p0 = 101325.0f;
  EXPECT_FLOAT_EQ(lps25hb_altitude_m(p0, p0), 0.0f);
  // ISA: 1000 m above sea level is 89874.6 Pa; 10 m is about 120 Pa below p0.
  EXPECT_NEAR(lps25hb_altitude_m(89874.6f, p0), 1000.0f, 0.5f);
  EXPECT_NEAR(lps25hb_altitude_m(p0 - 119.9f, p0), 10.0f, 0.05f);
}
