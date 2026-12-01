// Bridge protocol: CRC and COBS against published vectors, message round trips, and the
// stream decoder's recovery from every kind of damage a serial link can do.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include "bridge_proto.h"

#include <string>

#define GOLDEN_TELEM "03030701010487d61201010101010103803f010102400103404001010280010102bf010380bf0103803f0101010101010101010101010103803e0103803e0127803e6f12033b6f12033b6f12033b6f12833a6f12033ba69b443b0ad723bc0ad723bc0ad723bc01010101010320410103a0410103164404401644048016440ac01644d6012c01030103ece500"

namespace {

using Bytes = std::vector<uint8_t>;

Bytes cobs(const Bytes& in) {
  Bytes out(in.size() + in.size() / 254 + 2);
  out.resize(bridge_cobs_encode(in.data(), in.size(), out.data()));
  return out;
}

bridge_sensor_t sample_sensor(uint32_t seq) {
  bridge_sensor_t s{};
  s.seq = seq;
  s.time_us = 0x0123456789ABull + seq;
  const float v[3] = {1.5f, -0.0f, 3.25e-5f};
  for (int i = 0; i < 3; ++i) {
    s.gyro[i] = v[i] * static_cast<float>(seq + 1);
    s.accel[i] = -9.80665f + static_cast<float>(i);
    s.pos[i] = 10.0f * static_cast<float>(i) + 0.001f;
    s.vel[i] = -0.5f;
    s.mag[i] = 22.0f * static_cast<float>(i) - 42.0f;
    s.gps_pos[i] = s.pos[i] + 0.8f;
    s.gps_vel[i] = 0.25f;
  }
  s.gps_age = 0.1f;
  s.pressure_pa = 101325.0f;
  s.baro_temp_c = -12.75f;
  s.q[0] = 0.9238795f;
  s.q[1] = 0.0f;
  s.q[2] = 0.3826834f;
  s.q[3] = 0.0f;  // zero bytes inside the payload: exercises COBS
  s.flags = BRIDGE_SENSOR_IMU | BRIDGE_SENSOR_BARO | BRIDGE_SENSOR_TRUTH;
  return s;
}

Bytes frame_of(const bridge_sensor_t& s) {
  Bytes f(BRIDGE_MAX_FRAME);
  f.resize(bridge_encode_sensor(&s, f.data(), f.size()));
  return f;
}

std::vector<bridge_msg_t> feed(bridge_decoder_t& d, const Bytes& stream) {
  std::vector<bridge_msg_t> got;
  bridge_msg_t m;
  for (uint8_t b : stream) {
    if (bridge_decoder_push(&d, b, &m)) got.push_back(m);
  }
  return got;
}

}  // namespace

TEST(BridgeCrc, CcittFalseCheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(bridge_crc16(reinterpret_cast<const uint8_t*>(s), 9), 0x29B1);
}

TEST(BridgeCobs, PublishedVectors) {
  // Examples from Cheshire & Baker / Wikipedia (encoded data without the delimiter).
  EXPECT_EQ(cobs({0x00}), (Bytes{0x01, 0x01}));
  EXPECT_EQ(cobs({0x00, 0x00}), (Bytes{0x01, 0x01, 0x01}));
  EXPECT_EQ(cobs({0x00, 0x11, 0x00}), (Bytes{0x01, 0x02, 0x11, 0x01}));
  EXPECT_EQ(cobs({0x11, 0x22, 0x00, 0x33}), (Bytes{0x03, 0x11, 0x22, 0x02, 0x33}));
  EXPECT_EQ(cobs({0x11, 0x22, 0x33, 0x44}), (Bytes{0x05, 0x11, 0x22, 0x33, 0x44}));
  EXPECT_EQ(cobs({0x11, 0x00, 0x00, 0x00}), (Bytes{0x02, 0x11, 0x01, 0x01, 0x01}));
  Bytes b254(254), b255a(255), b255b(255);
  for (int i = 0; i < 254; ++i) b254[i] = static_cast<uint8_t>(i + 1);       // 01..FE
  for (int i = 0; i < 255; ++i) b255a[i] = static_cast<uint8_t>(i);          // 00..FE
  for (int i = 0; i < 255; ++i) b255b[i] = static_cast<uint8_t>(i + 1);      // 01..FF
  Bytes e254{0xFF};
  e254.insert(e254.end(), b254.begin(), b254.end());
  EXPECT_EQ(cobs(b254), e254);  // a full block that ends the data: no trailing code
  Bytes e255a{0x01, 0xFF};
  e255a.insert(e255a.end(), b255a.begin() + 1, b255a.end());
  EXPECT_EQ(cobs(b255a), e255a);
  Bytes e255b{0xFF};
  e255b.insert(e255b.end(), b255b.begin(), b255b.begin() + 254);
  e255b.push_back(0x02);
  e255b.push_back(0xFF);
  EXPECT_EQ(cobs(b255b), e255b);
}

TEST(BridgeCobs, RoundTripsRandomDataAndNeverEmitsZero) {
  std::mt19937 rng(7);
  for (int trial = 0; trial < 2000; ++trial) {
    Bytes in(rng() % 600);
    for (auto& b : in) b = (rng() % 4 == 0) ? 0 : static_cast<uint8_t>(rng());
    const Bytes enc = cobs(in);
    EXPECT_LE(enc.size(), in.size() + in.size() / 254 + 1);
    for (uint8_t b : enc) ASSERT_NE(b, 0);
    Bytes dec(in.size() + 1);
    const size_t n = bridge_cobs_decode(enc.data(), enc.size(), dec.data(), dec.size());
    dec.resize(n);
    ASSERT_EQ(dec, in) << "trial " << trial;
  }
}

TEST(BridgeCobs, MalformedInputIsRejected) {
  uint8_t out[16];
  const uint8_t truncated[] = {0x05, 0x11, 0x22};  // promises 4 bytes, has 2
  EXPECT_EQ(bridge_cobs_decode(truncated, sizeof truncated, out, sizeof out), 0u);
  const uint8_t embedded_zero[] = {0x03, 0x11, 0x00, 0x22};
  EXPECT_EQ(bridge_cobs_decode(embedded_zero, sizeof embedded_zero, out, sizeof out), 0u);
  const uint8_t big[] = {0x05, 0x11, 0x22, 0x33, 0x44};
  EXPECT_EQ(bridge_cobs_decode(big, sizeof big, out, 3), 0u);  // no room
}

TEST(BridgeMessages, SensorRoundTripIsBitExact) {
  bridge_sensor_t s = sample_sensor(41);
  s.gyro[1] = std::numeric_limits<float>::denorm_min();
  s.accel[0] = std::numeric_limits<float>::infinity();
  const Bytes f = frame_of(s);
  ASSERT_GT(f.size(), 0u);
  EXPECT_LE(f.size(), BRIDGE_MAX_FRAME);
  EXPECT_EQ(f.back(), 0x00);
  for (size_t i = 0; i + 1 < f.size(); ++i) ASSERT_NE(f[i], 0x00);
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  const auto got = feed(d, f);
  ASSERT_EQ(got.size(), 1u);
  ASSERT_EQ(got[0].type, BRIDGE_MSG_SENSOR);
  EXPECT_EQ(std::memcmp(&got[0].u.sensor.gyro, &s.gyro, sizeof s.gyro), 0);
  EXPECT_EQ(got[0].u.sensor.seq, 41u);
  EXPECT_EQ(got[0].u.sensor.time_us, s.time_us);
  EXPECT_EQ(got[0].u.sensor.accel[0], s.accel[0]);
  EXPECT_FLOAT_EQ(got[0].u.sensor.q[2], 0.3826834f);
  EXPECT_FLOAT_EQ(got[0].u.sensor.pressure_pa, 101325.0f);
  EXPECT_EQ(got[0].u.sensor.flags, s.flags);
  EXPECT_EQ(std::memcmp(&got[0].u.sensor.mag, &s.mag, sizeof s.mag), 0);
  EXPECT_EQ(std::memcmp(&got[0].u.sensor.gps_pos, &s.gps_pos, sizeof s.gps_pos), 0);
  EXPECT_EQ(std::memcmp(&got[0].u.sensor.gps_vel, &s.gps_vel, sizeof s.gps_vel), 0);
  EXPECT_EQ(got[0].u.sensor.gps_age, 0.1f);
}

TEST(BridgeMessages, MotorRoundTripAndWireLayout) {
  bridge_motor_t m{};
  m.seq = 0x01020304;
  m.sensor_seq = 77;
  for (int i = 0; i < 4; ++i) m.rotor_cmd[i] = 600.0f + static_cast<float>(i);
  m.flags = 1;
  Bytes f(BRIDGE_MAX_FRAME);
  f.resize(bridge_encode_motor(&m, f.data(), f.size()));
  // Decode the COBS by hand and check the little-endian layout of the payload.
  Bytes payload(64);
  payload.resize(bridge_cobs_decode(f.data(), f.size() - 1, payload.data(), payload.size()));
  ASSERT_EQ(payload.size(), 1u + BRIDGE_MOTOR_BODY + 2u);
  EXPECT_EQ(payload[0], BRIDGE_MSG_MOTOR);
  EXPECT_EQ((Bytes{payload[1], payload[2], payload[3], payload[4]}), (Bytes{0x04, 0x03, 0x02, 0x01}));
  const uint16_t crc = bridge_crc16(payload.data(), payload.size() - 2);
  EXPECT_EQ(payload[payload.size() - 2], crc & 0xFF);
  EXPECT_EQ(payload[payload.size() - 1], crc >> 8);

  bridge_decoder_t d;
  bridge_decoder_init(&d);
  const auto got = feed(d, f);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].u.motor.sensor_seq, 77u);
  EXPECT_FLOAT_EQ(got[0].u.motor.rotor_cmd[3], 603.0f);
}

TEST(BridgeDecoder, StreamOfFramesSplitAnywhere) {
  // 500 frames back to back, fed in random-sized pieces: every one arrives, in order.
  std::mt19937 rng(3);
  Bytes stream;
  for (uint32_t k = 0; k < 500; ++k) {
    const Bytes f = frame_of(sample_sensor(k));
    stream.insert(stream.end(), f.begin(), f.end());
  }
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  std::vector<bridge_msg_t> got;
  size_t i = 0;
  while (i < stream.size()) {
    const size_t n = std::min<size_t>(1 + rng() % 40, stream.size() - i);
    const auto part = feed(d, Bytes(stream.begin() + i, stream.begin() + i + n));
    got.insert(got.end(), part.begin(), part.end());
    i += n;
  }
  ASSERT_EQ(got.size(), 500u);
  for (uint32_t k = 0; k < 500; ++k) ASSERT_EQ(got[k].u.sensor.seq, k);
  EXPECT_EQ(d.crc_errors + d.bad_frames + d.overflows, 0u);
}

TEST(BridgeDecoder, RecoversFromEveryKindOfDamage) {
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  Bytes stream{0x13, 0x37, 0xFF, 0x00};  // line noise before the first frame
  const Bytes f1 = frame_of(sample_sensor(1)), f2 = frame_of(sample_sensor(2)),
              f3 = frame_of(sample_sensor(3)), f4 = frame_of(sample_sensor(4)),
              f5 = frame_of(sample_sensor(5));
  Bytes corrupt = f2;
  corrupt[10] ^= 0x01;                                 // one flipped bit
  Bytes truncated(f3.begin(), f3.begin() + 20);        // bytes lost mid-frame
  truncated.push_back(0x00);
  Bytes runaway(300, 0x55);                            // a lost delimiter: an overlong run
  stream.insert(stream.end(), f1.begin(), f1.end());
  stream.insert(stream.end(), corrupt.begin(), corrupt.end());
  stream.insert(stream.end(), truncated.begin(), truncated.end());
  stream.insert(stream.end(), f4.begin(), f4.end());
  stream.insert(stream.end(), runaway.begin(), runaway.end());
  stream.push_back(0x00);
  stream.insert(stream.end(), f5.begin(), f5.end());
  const auto got = feed(d, stream);
  ASSERT_EQ(got.size(), 3u);
  EXPECT_EQ(got[0].u.sensor.seq, 1u);
  EXPECT_EQ(got[1].u.sensor.seq, 4u);
  EXPECT_EQ(got[2].u.sensor.seq, 5u);
  EXPECT_EQ(d.frames, 3u);
  // The noise, the flipped bit and the truncated frame are each rejected once. Which
  // counter catches a truncation depends on where the cut falls: an impossible COBS
  // code (bad frame) or a decodable but wrong payload (CRC).
  EXPECT_EQ(d.crc_errors + d.bad_frames, 3u);
  EXPECT_GE(d.crc_errors, 1u);   // at least the flipped bit
  EXPECT_EQ(d.overflows, 1u);    // the runaway
}

TEST(BridgeDecoder, CrcCatchesEverySingleBitError) {
  const Bytes f = frame_of(sample_sensor(9));
  int accepted = 0;
  for (size_t byte = 0; byte + 1 < f.size(); ++byte) {
    for (int bit = 0; bit < 8; ++bit) {
      Bytes g = f;
      g[byte] ^= static_cast<uint8_t>(1u << bit);
      bridge_decoder_t d;
      bridge_decoder_init(&d);
      bridge_msg_t m;
      for (uint8_t b : g) {
        if (bridge_decoder_push(&d, b, &m) && m.u.sensor.seq == 9) ++accepted;
      }
    }
  }
  EXPECT_EQ(accepted, 0);
}

TEST(BridgeDecoder, RandomBytesNeverCrashOrDecodeAsGarbage) {
  // Not a proof, but with type and exact length checks on top of the CRC, random noise
  // should essentially never pass as a frame.
  std::mt19937 rng(11);
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  bridge_msg_t m;
  int accepted = 0;
  for (int i = 0; i < 2'000'000; ++i) {
    const uint8_t b = (rng() % 50 == 0) ? 0 : static_cast<uint8_t>(rng());
    accepted += bridge_decoder_push(&d, b, &m);
  }
  EXPECT_EQ(accepted, 0);
  EXPECT_GT(d.bad_frames + d.crc_errors + d.overflows, 1000u);
}

// The ground station decodes TELEM and TRUTH in Python (ros2_ws/src/qr_ground); both
// sides are pinned to these exact frames.
bridge_telem_t golden_telem() {
  bridge_telem_t m{};
  m.seq = 7;
  m.time_us = 1234567;
  for (int i = 0; i < 3; ++i) {
    m.pos[i] = 1.0f + static_cast<float>(i);
    m.vel[i] = -0.5f * static_cast<float>(i);
    m.pos_sigma[i] = 0.25f;
    m.att_sigma[i] = 0.002f;
    m.gyro_bias[i] = 0.001f * static_cast<float>(i + 1);
    m.accel_bias[i] = -0.01f;
    m.pos_sp[i] = 10.0f * static_cast<float>(i);
  }
  m.q[0] = 1.0f;
  for (int i = 0; i < 4; ++i) m.rotor_cmd[i] = 600.0f + static_cast<float>(i);
  m.rate_exec_us = 470;
  m.est_step_us = 300;
  m.est_status = BRIDGE_TELEM_RUNNING | BRIDGE_TELEM_ARMED;
  m.rejected = 1;
  return m;
}

std::string hex(const Bytes& b) {
  std::string s;
  char buf[3];
  for (uint8_t x : b) {
    std::snprintf(buf, sizeof buf, "%02x", x);
    s += buf;
  }
  return s;
}

TEST(BridgeMessages, TelemAndTruthRoundTrip) {
  const bridge_telem_t m = golden_telem();
  Bytes f(BRIDGE_MAX_FRAME);
  f.resize(bridge_encode_telem(&m, f.data(), f.size()));
  bridge_truth_t t{};
  t.time_us = 99;
  t.pos[2] = 10.0f;
  t.q[0] = 1.0f;
  t.ref[0] = 2.0f;
  Bytes g(BRIDGE_MAX_FRAME);
  g.resize(bridge_encode_truth(&t, g.data(), g.size()));
  f.insert(f.end(), g.begin(), g.end());
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  const auto got = feed(d, f);
  ASSERT_EQ(got.size(), 2u);
  ASSERT_EQ(got[0].type, BRIDGE_MSG_TELEM);
  EXPECT_EQ(std::memcmp(&got[0].u.telem.rotor_cmd, &m.rotor_cmd, sizeof m.rotor_cmd), 0);
  EXPECT_EQ(got[0].u.telem.rate_exec_us, 470);
  EXPECT_EQ(got[0].u.telem.est_status, m.est_status);
  ASSERT_EQ(got[1].type, BRIDGE_MSG_TRUTH);
  EXPECT_EQ(got[1].u.truth.time_us, 99u);
  EXPECT_EQ(got[1].u.truth.ref[0], 2.0f);
}

TEST(BridgeMessages, TelemGoldenFrame) {
  const bridge_telem_t m = golden_telem();
  Bytes f(BRIDGE_MAX_FRAME);
  f.resize(bridge_encode_telem(&m, f.data(), f.size()));
  EXPECT_EQ(hex(f), GOLDEN_TELEM) << hex(f);
}

TEST(BridgeMessages, TrajRoundTrip) {
  bridge_traj_t m{};
  m.index = 3;
  m.count = 8;
  m.flags = BRIDGE_TRAJ_PERIODIC;
  m.duration = 1.25f;
  for (int ax = 0; ax < 3; ++ax)
    for (int k = 0; k < 8; ++k) m.c[ax][k] = static_cast<float>(ax * 10 + k) - 0.5f;
  Bytes f(BRIDGE_MAX_FRAME);
  f.resize(bridge_encode_traj(&m, f.data(), f.size()));
  bridge_decoder_t d;
  bridge_decoder_init(&d);
  const auto got = feed(d, f);
  ASSERT_EQ(got.size(), 1u);
  ASSERT_EQ(got[0].type, BRIDGE_MSG_TRAJ);
  EXPECT_EQ(got[0].u.traj.index, 3);
  EXPECT_EQ(got[0].u.traj.count, 8);
  EXPECT_EQ(got[0].u.traj.duration, 1.25f);
  EXPECT_EQ(std::memcmp(got[0].u.traj.c, m.c, sizeof m.c), 0);
}
