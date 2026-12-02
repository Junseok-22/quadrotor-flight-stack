// Failure scenarios (failures.hpp), 3 seeds of sensor noise each: rotor failures detected
// and isolated in time, GPS outages flown through, a GPS lock-out recovered, a gust on
// the estimate. (No false rotor-failure alarm in the standard scenarios is gated in
// test_scenarios.cpp, through run_scenario.)
#include <gtest/gtest.h>

#include "qsim/failures.hpp"

using namespace qsim;

class RotorFailure : public ::testing::TestWithParam<RotorFailureCase> {};

TEST_P(RotorFailure, DetectedAndIsolated) {
  for (std::uint64_t seed = 1; seed <= 3; ++seed) {
    const RotorFailureResult r = run_rotor_failure(GetParam(), seed);
    EXPECT_TRUE(r.passed) << GetParam().name << ", seed " << seed << ": " << r.failure;
    EXPECT_LT(r.peak_shortfall_before, 0.25) << "margin below the 0.5 N threshold while healthy";
  }
}

INSTANTIATE_TEST_SUITE_P(Cases, RotorFailure, ::testing::ValuesIn(rotor_failure_cases()),
                         [](const auto& p) { return "case" + std::to_string(p.index); });

class EstFailure : public ::testing::TestWithParam<EstFailureCase> {};

TEST_P(EstFailure, FlownThrough) {
  for (std::uint64_t seed = 1; seed <= 3; ++seed) {
    const EstFailureResult r = run_est_failure(GetParam(), seed);
    std::string why;
    for (const auto& f : r.failures) why += f + "; ";
    EXPECT_TRUE(r.passed) << GetParam().name << ", seed " << seed << ": " << why;
  }
}

INSTANTIATE_TEST_SUITE_P(Cases, EstFailure, ::testing::ValuesIn(est_failure_cases()),
                         [](const auto& p) { return "case" + std::to_string(p.index); });
