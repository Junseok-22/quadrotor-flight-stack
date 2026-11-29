#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <vector>

#include "qsim/quadrotor.hpp"
#include "qsim/sensors.hpp"

using namespace qsim;

namespace {

constexpr double kDt = 1e-3;

Truth at_rest_level(double t = 0.0) {
  Truth tr;
  tr.t = t;
  tr.specific_force_b = Vec3(0, 0, 9.80665);  // e.g. sitting on the ground
  return tr;
}

struct Stats {
  Vec3 mean = Vec3::Zero();
  Vec3 std = Vec3::Zero();
};

Stats stats(const std::vector<Vec3>& xs) {
  Stats s;
  for (const auto& x : xs) s.mean += x;
  s.mean /= static_cast<double>(xs.size());
  for (const auto& x : xs) s.std += (x - s.mean).cwiseAbs2();
  s.std = (s.std / static_cast<double>(xs.size() - 1)).cwiseSqrt();
  return s;
}

}  // namespace

TEST(Sensors, IsaRoundTrip) {
  EXPECT_NEAR(isa_pressure(0.0), 101325.0, 1e-9);
  EXPECT_NEAR(isa_pressure(1000.0), 89874.6, 1.0);  // standard table value
  for (double h : {-100.0, 0.0, 37.5, 1500.0}) EXPECT_NEAR(isa_altitude(isa_pressure(h)), h, 1e-6);
}

TEST(Sensors, SpecificForceHoverAndFreeFall) {
  const Quadrotor quad;
  QuadState s;
  s.rotor_speed.setConstant(quad.hover_rotor_speed());
  EXPECT_LT((quad.specific_force(s, {}) - Vec3(0, 0, 9.80665)).norm(), 1e-9);
  s.rotor_speed.setZero();
  EXPECT_LT(quad.specific_force(s, {}).norm(), 1e-12);  // free fall: accelerometer reads zero
}

TEST(Sensors, IdealSensorsReturnTruth) {
  SensorSuite suite(SensorParams::ideal(), 1, kDt);
  Truth tr;
  tr.x.p = Vec3(1, 2, 30);
  tr.x.v = Vec3(-1, 0.5, 2);
  tr.x.w = Vec3(0.1, -0.2, 0.3);
  tr.specific_force_b = Vec3(0.5, 0, 9.8);
  const SensorOutput out = suite.update(0, tr);
  ASSERT_TRUE(out.imu && out.baro && out.mag && out.gps);
  EXPECT_LT((out.imu->gyro - tr.x.w).norm(), 1e-15);
  EXPECT_LT((out.imu->accel - tr.specific_force_b).norm(), 1e-15);
  EXPECT_NEAR(out.baro->altitude_m, 30.0, 1e-6);
  EXPECT_LT((out.gps->pos - tr.x.p).norm(), 1e-15);
  EXPECT_LT((out.gps->vel - tr.x.v).norm(), 1e-15);
}

TEST(Sensors, MagRotatesWithYaw) {
  // Yawed +90 deg (nose pointing north): body x sees the north component.
  SensorParams p = SensorParams::ideal();
  Mag mag(p.mag, 1);
  Truth tr;
  tr.x.q = quat::exp(Vec3(0, 0, std::numbers::pi / 2));
  const Vec3 m = mag.sample(tr).field_ut;
  EXPECT_LT((m - Vec3(p.mag.field_world.y(), 0.0, p.mag.field_world.z())).norm(), 1e-12);
}

TEST(Sensors, MultiRateCounts) {
  SensorSuite suite(SensorParams{}, 7, kDt);
  int imu = 0, baro = 0, mag = 0, gps = 0;
  for (std::uint64_t k = 0; k < 1000; ++k) {  // 1 s
    const SensorOutput o = suite.update(k, at_rest_level(k * kDt));
    imu += o.imu.has_value();
    baro += o.baro.has_value();
    mag += o.mag.has_value();
    gps += o.gps.has_value();
  }
  EXPECT_EQ(imu, 1000);
  EXPECT_EQ(mag, 100);
  EXPECT_EQ(baro, 50);
  EXPECT_EQ(gps, 10);
}

TEST(Sensors, RejectsRateThatDoesNotDivideSimRate) {
  SensorParams p;
  p.gps.rate_hz = 7.0;
  EXPECT_THROW(SensorSuite(p, 1, kDt), std::invalid_argument);
}

TEST(Sensors, GpsReportsDelayedState) {
  SensorParams p = SensorParams::ideal();
  p.gps.latency = 0.1;
  SensorSuite suite(p, 1, kDt);
  const Vec3 vel(2.0, -1.0, 0.5);
  std::optional<GpsSample> last;
  for (std::uint64_t k = 0; k <= 1000; ++k) {
    Truth tr;
    tr.t = k * kDt;
    tr.x.p = vel * tr.t;
    tr.x.v = vel;
    if (auto o = suite.update(k, tr).gps) last = o;
  }
  ASSERT_TRUE(last);
  EXPECT_NEAR(last->t_arrival, 1.0, 1e-12);
  EXPECT_NEAR(last->t_valid, 0.9, 1e-12);
  EXPECT_LT((last->pos - vel * 0.9).norm(), 1e-12);
}

TEST(Sensors, ImuWhiteNoiseMatchesDensity) {
  SensorParams p;
  p.imu.gyro_bias_random_walk = p.imu.accel_bias_random_walk = 0.0;  // isolate white noise
  Imu imu(p.imu, 42);
  std::vector<Vec3> g, a;
  const Truth tr = at_rest_level();
  for (int i = 0; i < 20000; ++i) {
    const ImuSample s = imu.sample(tr);
    g.push_back(s.gyro);
    a.push_back(s.accel);
  }
  const double sq = std::sqrt(1.0 / p.imu.rate_hz);
  const Stats gs = stats(g), as = stats(a);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(gs.std(i), p.imu.gyro_noise_density / sq, 0.03 * p.imu.gyro_noise_density / sq);
    EXPECT_NEAR(as.std(i), p.imu.accel_noise_density / sq, 0.03 * p.imu.accel_noise_density / sq);
  }
  // Mean = truth + (constant) turn-on bias, within 5 standard errors of the 3-axis mean.
  const double se = 5.0 * std::sqrt(3.0 / static_cast<double>(g.size()));
  EXPECT_LT((gs.mean - imu.gyro_bias()).norm(), se * p.imu.gyro_noise_density / sq);
  EXPECT_LT((as.mean - tr.specific_force_b - imu.accel_bias()).norm(),
            se * p.imu.accel_noise_density / sq);
}

TEST(Sensors, ImuBiasRandomWalkGrowsAsSqrtTime) {
  // Var(b(T)) = rw^2 * T for a random walk started at zero. Check across many seeds.
  SensorParams p = SensorParams::ideal();
  p.imu.gyro_bias_random_walk = 1e-3;
  const double T = 1.0;
  const int runs = 400;
  double var = 0.0;
  for (int r = 0; r < runs; ++r) {
    Imu imu(p.imu, 1000 + r);
    for (int i = 0; i < static_cast<int>(T * p.imu.rate_hz); ++i) imu.sample(at_rest_level());
    var += imu.gyro_bias().squaredNorm() / 3.0;
  }
  var /= runs;
  EXPECT_NEAR(var, 1e-6 * T, 0.15e-6 * T);
}

TEST(Sensors, SameSeedIsDeterministic) {
  SensorSuite a(SensorParams{}, 99, kDt), b(SensorParams{}, 99, kDt);
  for (std::uint64_t k = 0; k < 500; ++k) {
    const SensorOutput oa = a.update(k, at_rest_level(k * kDt));
    const SensorOutput ob = b.update(k, at_rest_level(k * kDt));
    ASSERT_EQ(oa.imu->gyro, ob.imu->gyro);
    if (oa.gps) {
      ASSERT_EQ(oa.gps->pos, ob.gps->pos);
    }
  }
}
