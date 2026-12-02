// Failure scenarios (sim/include/qsim/failures.hpp): rotor failures and their detection,
// GPS outages and lock-out recovery, a gust on the estimate. Prints a markdown table;
// exits non-zero if any fails.
//   qsim_failures [--seeds N] [--log-dir DIR]   (each scenario over N seeds; DIR: CSV traces of seed 1)
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "qsim/failures.hpp"

using namespace qsim;

int main(int argc, char** argv) {
  int seeds = 5;
  std::string dir;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--seeds" && i + 1 < argc) seeds = std::atoi(argv[++i]);
    else if (std::string(argv[i]) == "--log-dir" && i + 1 < argc) dir = argv[++i];
  }
  if (!dir.empty()) {  // seed 1 traces for the plot
    const auto rc = rotor_failure_cases();
    CsvLogger r0(dir + "/rotor_dead.csv", {"t", "s0", "s1", "s2", "s3", "failed"});
    run_rotor_failure(rc[2], 1, &r0);
    CsvLogger r1(dir + "/rotor_partial.csv", {"t", "s0", "s1", "s2", "s3", "failed"});
    run_rotor_failure(rc[5], 1, &r1);
    const auto ec = est_failure_cases();
    const std::vector<std::string> cols = {"t",    "ex", "ey",    "var_h", "total_err", "resets", "tilt",
                                           "x",    "y",  "est_x", "est_y", "ref_x",     "ref_y"};
    CsvLogger e0(dir + "/gps_outage.csv", cols);
    run_est_failure(ec[0], 1, &e0);
    CsvLogger e1(dir + "/gps_lockout.csv", cols);
    run_est_failure(ec[2], 1, &e1);
    CsvLogger e2(dir + "/gps_outage_figure8.csv", cols);
    run_est_failure(ec[1], 1, &e2);
  }
  bool ok = true;
  std::printf("| Rotor failure | Pass | Identified | Latency, worst of %d seeds | Detector peak while healthy |\n", seeds);
  std::printf("|---|---|---|---|---|\n");
  for (const auto& c : rotor_failure_cases()) {
    double worst = 0.0, peak = 0.0;
    bool pass = true, right = true;
    std::string why;
    for (int s = 1; s <= seeds; ++s) {
      const auto r = run_rotor_failure(c, static_cast<std::uint64_t>(s));
      worst = std::max(worst, r.latency);
      peak = std::max(peak, r.peak_shortfall_before);
      right &= r.identified == c.rotor;
      if (!r.passed) {
        pass = false;
        why = r.failure;
      }
    }
    ok &= pass;
    std::printf("| %s | %s | %s | %.0f ms (limit %.0f) | %.2f N (threshold 0.50) |%s\n", c.name.c_str(),
                pass ? "✅" : "❌", right ? "yes" : "no", 1e3 * worst, 1e3 * c.max_latency, peak,
                pass ? "" : (" " + why).c_str());
  }
  std::printf("\n| Estimated flight | Pass | Max error | Max error, settled | Drift over the outage / its predicted σ | GPS resets | Max tilt |\n");
  std::printf("|---|---|---|---|---|---|---|\n");
  for (const auto& c : est_failure_cases()) {
    double me = 0, ms = 0, ratio = 0, tilt = 0;
    int resets_min = 1 << 30, resets_max = 0;
    bool pass = true;
    std::string why;
    for (int s = 1; s <= seeds; ++s) {
      const auto r = run_est_failure(c, static_cast<std::uint64_t>(s));
      me = std::max(me, r.max_total_err);
      ms = std::max(ms, r.max_err_settled);
      if (r.outage_nav_sigma > 0) ratio = std::max(ratio, r.outage_nav_err / r.outage_nav_sigma);
      tilt = std::max(tilt, r.max_tilt_deg);
      resets_min = std::min(resets_min, r.resets);
      resets_max = std::max(resets_max, r.resets);
      if (!r.passed) {
        pass = false;
        why = r.failures.front();
      }
    }
    ok &= pass;
    std::printf("| %s | %s | %.2f m | %.2f m | %s | %d-%d | %.1f° |%s\n", c.name.c_str(), pass ? "✅" : "❌", me, ms,
                c.outage_len > 0 ? (std::to_string(ratio).substr(0, 4)).c_str() : "–", resets_min, resets_max, tilt,
                pass ? "" : (" " + why).c_str());
  }
  return ok ? 0 : 1;
}
