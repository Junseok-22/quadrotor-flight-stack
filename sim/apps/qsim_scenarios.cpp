// Scenario suite: runs standard_scenarios() over one or more seeds, prints a markdown
// report (worst case over seeds per metric) and exits non-zero if any run fails.
//   qsim_scenarios [--seeds N] [--first-seed S] [--filter SUBSTR] [--log-dir DIR] [--report FILE]
//     runs seeds S .. S+N-1 (default 1 .. N); --log-dir writes
//     DIR/<scenario>_<controller>.csv for the first seed.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "qsim/scenario.hpp"

using namespace qsim;

namespace {

struct Aggregate {
  const Scenario* s = nullptr;
  int runs = 0, passed = 0;
  ScenarioResult worst;
  std::vector<double> rms, max;  // per seed
  std::vector<std::string> failures;
};

double median(std::vector<double> v) {
  if (v.empty()) return std::nan("");
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

std::string num(double v, double scale, int prec) {
  if (!std::isfinite(v)) return "–";
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.*f", prec, v * scale);
  return buf;
}

void merge(Aggregate& a, const ScenarioResult& r) {
  ScenarioResult& w = a.worst;
  if (a.runs == 0) {
    w = r;
  } else {
    w.rms_err = std::max(w.rms_err, r.rms_err);
    w.max_err = std::max(w.max_err, r.max_err);
    w.final_err = std::max(w.final_err, r.final_err);
    w.settle_time = std::max(w.settle_time, r.settle_time);
    w.max_tilt_deg = std::max(w.max_tilt_deg, r.max_tilt_deg);
    w.min_altitude = std::min(w.min_altitude, r.min_altitude);
    w.mission_time = std::isnan(w.mission_time) || std::isnan(r.mission_time)
                         ? w.mission_time + r.mission_time  // NaN stays NaN
                         : std::max(w.mission_time, r.mission_time);
    w.max_overshoot = std::max(w.max_overshoot, r.max_overshoot);
    w.max_cross_track = std::max(w.max_cross_track, r.max_cross_track);
    w.recover_time = std::max(w.recover_time, r.recover_time);
    w.saturated_frac = std::max(w.saturated_frac, r.saturated_frac);
    w.max_wind = std::max(w.max_wind, r.max_wind);
    w.fdi_peak_shortfall = std::max(w.fdi_peak_shortfall, r.fdi_peak_shortfall);
  }
  ++a.runs;
  a.rms.push_back(r.rms_err);
  a.max.push_back(r.max_err);
  if (r.passed) {
    ++a.passed;
  } else {
    for (const std::string& f : r.failures) {
      a.failures.push_back("seed " + std::to_string(r.seed) + ": " + f);
    }
  }
}

std::string report(const std::vector<Aggregate>& aggs, int seeds) {
  std::ostringstream o;
  const bool mc = seeds > 1;
  const char* rms_h = mc ? "RMS err [cm] p50 / worst" : "RMS err [cm]";
  const char* max_h = mc ? "Max err [cm] p50 / worst" : "Max err [cm]";
  o << "| Scenario | Controller | Pass | " << rms_h << " | " << max_h << " | Final err [cm] | "
       "Settle [s] | Max tilt [deg] | Min alt [m] | Mission [s] | Overshoot [cm] | "
       "Cross-track [cm] | Recover [s] | Mixer sat [%] | Peak wind [m/s] | Rotor-failure detector peak [N] |\n";
  o << "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
  for (const Aggregate& a : aggs) {
    const ScenarioResult& w = a.worst;
    const bool mission = !a.s->waypoints.empty();
    const bool scored = std::isfinite(a.s->limits.rms_err) || std::isfinite(a.s->limits.max_err);
    o << "| " << a.s->name << " | " << controller_name(a.s->controller) << " | "
      << (a.passed == a.runs ? "✅" : "❌") << " " << a.passed << "/" << a.runs << " | "
      << (!scored ? "–" : mc ? num(median(a.rms), 100, 1) + " / " + num(w.rms_err, 100, 1) : num(w.rms_err, 100, 1))
      << " | "
      << (!scored ? "–" : mc ? num(median(a.max), 100, 1) + " / " + num(w.max_err, 100, 1) : num(w.max_err, 100, 1))
      << " | " << num(w.final_err, 100, 1) << " | "
      << (std::isfinite(a.s->limits.settle_time) ? num(w.settle_time, 1, 2) : "–") << " | "
      << num(w.max_tilt_deg, 1, 1) << " | "
      << num(w.min_altitude, 1, 2) << " | " << (mission ? num(w.mission_time, 1, 2) : "–") << " | "
      << (mission ? num(w.max_overshoot, 100, 1) : "–") << " | "
      << (mission ? num(w.max_cross_track, 100, 1) : "–") << " | "
      << (std::isfinite(a.s->limits.recover_time) ? num(w.recover_time, 1, 2) : "–") << " | "
      << num(w.saturated_frac, 100, 1) << " | " << num(w.max_wind, 1, 1) << " | " << num(w.fdi_peak_shortfall, 1, 2)
      << " |\n";
  }
  o << "\nWorst case over " << seeds << (seeds == 1 ? " seed" : " seeds")
    << " (sensor noise and turbulence) per metric.\n";
  bool any = false;
  for (const Aggregate& a : aggs) {
    for (const std::string& f : a.failures) {
      if (!any) o << "\n**Failures**\n\n";
      any = true;
      o << "- " << a.s->name << " / " << controller_name(a.s->controller) << ", " << f << "\n";
    }
  }
  return o.str();
}

}  // namespace

int main(int argc, char** argv) {
  int seeds = 1, first_seed = 1;
  std::string filter, log_dir, report_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--seeds") {
      seeds = std::max(1, std::atoi(value().c_str()));
    } else if (a == "--first-seed") {
      first_seed = std::max(1, std::atoi(value().c_str()));
    } else if (a == "--filter") {
      filter = value();
    } else if (a == "--log-dir") {
      log_dir = value();
    } else if (a == "--report") {
      report_path = value();
    } else {
      std::fprintf(stderr,
                   "usage: %s [--seeds N] [--first-seed S] [--filter SUBSTR] [--log-dir DIR] "
                   "[--report FILE]\n",
                   argv[0]);
      return 2;
    }
  }

  const std::vector<Scenario> all = standard_scenarios();
  std::vector<Aggregate> aggs;
  for (const Scenario& base : all) {
    const std::string id = base.name + "_" + controller_name(base.controller);
    if (!filter.empty() && id.find(filter) == std::string::npos) continue;
    Aggregate a;
    a.s = &base;
    for (int seed = first_seed; seed < first_seed + seeds; ++seed) {
      Scenario s = base;
      s.seed = static_cast<std::uint64_t>(seed);
      if (!log_dir.empty() && seed == first_seed) {
        CsvLogger log(log_dir + "/" + id + ".csv", scenario_log_columns());
        merge(a, run_scenario(s, &log));
      } else {
        merge(a, run_scenario(s));
      }
    }
    std::fprintf(stderr, "%-28s %-10s %d/%d passed\n", base.name.c_str(),
                 controller_name(base.controller), a.passed, a.runs);
    aggs.push_back(std::move(a));
  }

  const std::string md = report(aggs, seeds);
  std::cout << md;
  if (!report_path.empty()) std::ofstream(report_path) << md;
  const bool ok = std::all_of(aggs.begin(), aggs.end(),
                              [](const Aggregate& a) { return a.passed == a.runs; });
  return ok && !aggs.empty() ? 0 : 1;
}
