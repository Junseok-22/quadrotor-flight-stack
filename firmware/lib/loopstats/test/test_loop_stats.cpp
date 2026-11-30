#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "loop_stats.h"

namespace {
constexpr uint32_t kP = 168000;  // 1 kHz at 168 MHz
}

TEST(LoopStats, PerfectlyPeriodicLoopHasNoJitter) {
  loop_stats_t s;
  loop_stats_init(&s, kP);
  for (uint32_t k = 0; k < 1000; ++k) {
    const uint32_t release = 5000 + k * kP;
    loop_stats_record(&s, release, release + 300, release + 1300);
  }
  loop_report_t r;
  loop_stats_take(&s, &r);
  EXPECT_EQ(r.n, 1000u);
  EXPECT_FLOAT_EQ(r.period_mean, kP);
  EXPECT_FLOAT_EQ(r.jitter_rms, 0.0f);
  EXPECT_FLOAT_EQ(r.jitter_max, 0.0f);
  EXPECT_FLOAT_EQ(r.latency_mean, 300.0f);
  EXPECT_FLOAT_EQ(r.exec_max, 1000.0f);
  EXPECT_EQ(r.misses, 0u);
}

TEST(LoopStats, JitterRmsAndMax) {
  // Start times alternate +-d around the ideal grid: periods alternate P + 2d and P - 2d.
  loop_stats_t s;
  loop_stats_init(&s, kP);
  const uint32_t d = 50;
  for (uint32_t k = 0; k < 101; ++k) {
    const uint32_t ideal = k * kP;
    const uint32_t start = (k % 2) ? ideal + d : ideal - d + 1000;
    loop_stats_record(&s, ideal, start, start + 10);
  }
  loop_report_t r;
  loop_stats_take(&s, &r);
  // |period - P| = |2d - 1000| for every pair -> rms = max = 900
  EXPECT_NEAR(r.jitter_max, 900.0f, 1e-3f);
  EXPECT_NEAR(r.jitter_rms, 900.0f, 1e-2f);
  EXPECT_NEAR(r.period_mean, kP, 900.0f);
}

TEST(LoopStats, CounterWrapAroundIsHarmless) {
  loop_stats_t s;
  loop_stats_init(&s, kP);
  uint32_t release = UINT32_MAX - 3 * kP;  // the 32-bit cycle counter wraps mid-run
  for (int k = 0; k < 10; ++k, release += kP) loop_stats_record(&s, release, release + 200, release + 900);
  loop_report_t r;
  loop_stats_take(&s, &r);
  EXPECT_FLOAT_EQ(r.period_min, kP);
  EXPECT_FLOAT_EQ(r.period_max, kP);
  EXPECT_FLOAT_EQ(r.latency_max, 200.0f);
  EXPECT_FLOAT_EQ(r.exec_max, 700.0f);
}

TEST(LoopStats, MissesLateStartsAndOverruns) {
  loop_stats_t s;
  loop_stats_init(&s, kP);
  loop_stats_record(&s, 0, 100, 200);
  loop_stats_record(&s, kP, kP + 100, kP + 200);                 // on time
  loop_stats_record(&s, 3 * kP, 3 * kP + 100, 3 * kP + 200);     // skipped a period
  loop_stats_record(&s, 4 * kP, 4 * kP + 100, 5 * kP + 200);     // ran longer than a period
  loop_report_t r;
  loop_stats_take(&s, &r);
  EXPECT_EQ(r.misses, 2u);
  EXPECT_EQ(r.total_misses, 2u);
}

TEST(LoopStats, TakeStartsANewWindowButKeepsLifetimeMaxima) {
  loop_stats_t s;
  loop_stats_init(&s, kP);
  loop_stats_record(&s, 0, 0, 100);
  loop_stats_record(&s, kP, kP + 5000, kP + 100 + 5000);  // 5000 cycles late
  loop_report_t r;
  loop_stats_take(&s, &r);
  EXPECT_FLOAT_EQ(r.latency_max, 5000.0f);
  loop_stats_record(&s, 2 * kP, 2 * kP, 2 * kP + 100);
  loop_stats_take(&s, &r);
  EXPECT_EQ(r.n, 1u);
  EXPECT_FLOAT_EQ(r.latency_max, 0.0f);          // window reset
  EXPECT_FLOAT_EQ(r.total_latency_max, 5000.0f);  // lifetime kept
  // The period across the window boundary still counts: start-to-start continues.
  EXPECT_FLOAT_EQ(r.period_max, kP - 5000.0f);
}

TEST(LoopStats, EmptyWindowReportsZeros) {
  loop_stats_t s;
  loop_stats_init(&s, kP);
  loop_report_t r;
  loop_stats_take(&s, &r);
  EXPECT_EQ(r.n, 0u);
  EXPECT_FLOAT_EQ(r.period_mean, 0.0f);
  EXPECT_FALSE(std::isnan(r.jitter_rms));
}
