// Minimum-snap planning: the figure-8 through 8 waypoints, its limits, how far it is from
// the analytic lemniscate it samples, and the vehicle (cascaded controller, true state)
// flying it and the analytic one.
//   qsim_min_snap [--waypoints N] [--csv out.csv]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

#include "qsim/closed_loop.hpp"
#include "qsim/csv_logger.hpp"
#include "qsim/min_snap.hpp"
#include "qsim/trajectory.hpp"

using namespace qsim;

namespace {

struct Flight {
  double rms, max;
};

Flight fly(const RefFn& ref, double duration, CsvLogger* log, const RefFn* other) {
  ClosedLoopConfig lc;
  lc.controller = Controller::Cascaded;
  lc.ideal_sensors = true;
  ClosedLoop loop(lc);
  loop.set_reference(ref);
  loop.start_on_reference();
  double sq = 0.0, mx = 0.0;
  long n = 0;
  for (long k = 0; k < std::lround(duration / 1e-3); ++k) {
    loop.step();
    const double t = loop.time();
    const Vec3 r = loop.reference_at(t).p, p = loop.state().body.p;
    if (t >= 2.0) {  // one figure-8 lap of settling is not needed; skip the first 2 s
      const double e = (p - r).norm();
      sq += e * e;
      mx = std::max(mx, e);
      ++n;
    }
    if (log && k % 10 == 0) {
      const Vec3 o = (*other)(t).p;
      const Vec3 v = loop.reference_at(t).v;
      log->write({t, r.x(), r.y(), p.x(), p.y(), o.x(), o.y(), v.x(), v.y()});
    }
  }
  return {std::sqrt(sq / static_cast<double>(n)), mx};
}

}  // namespace

int main(int argc, char** argv) {
  int nwp = 8;
  std::string csv;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--waypoints" && i + 1 < argc) nwp = std::atoi(argv[++i]);
    else if (a == "--csv" && i + 1 < argc) csv = argv[++i];
    else { std::fprintf(stderr, "usage: %s [--waypoints N] [--csv out.csv]\n", argv[0]); return 2; }
  }
  const Vec3 c(0, 0, 10);
  const MinSnapTrajectory tr = plan_figure8(c, nwp);
  const RefFn planned = traj_ref(tr.to_qr_traj(), c);
  const RefFn analytic = figure8(c, 2.0, 1.0, 8.0);
  // How far the planned path is from the lemniscate it samples: nearest-point distance.
  double dev = 0.0;
  for (int i = 0; i <= 2000; ++i) {
    const Vec3 p = tr.eval(tr.duration() * i / 2000.0);
    double best = 1e9;
    for (int j = 0; j <= 4000; ++j) best = std::min(best, (analytic(8.0 * j / 4000.0).p - p).norm());
    dev = std::max(dev, best);
  }
  std::printf("min-snap figure-8: %d waypoints, %zu segments, lap %.2f s (time scale %.2f for the limits), "
              "max %.2f m/s, %.2f m/s^2 per axis; up to %.1f cm off the lemniscate between waypoints\n",
              nwp, tr.T.size(), tr.duration(), tr.time_scale, tr.max_speed(), tr.max_accel(), 100.0 * dev);
  std::unique_ptr<CsvLogger> log;
  if (!csv.empty()) log = std::make_unique<CsvLogger>(csv, std::vector<std::string>{"t", "ref_x", "ref_y", "x", "y", "lem_x", "lem_y", "vx", "vy"});
  const Flight fp = fly(planned, 3.0 * tr.duration(), log.get(), &analytic);
  const Flight fa = fly(analytic, 3.0 * 8.0, nullptr, nullptr);
  std::printf("| Reference (cascaded controller, true state, 3 laps, from 2 s) | RMS error | Max error |\n|---|---|---|\n");
  std::printf("| Minimum-snap through %d waypoints | %.1f cm | %.1f cm |\n", nwp, 100 * fp.rms, 100 * fp.max);
  std::printf("| Analytic lemniscate, 8 s lap | %.1f cm | %.1f cm |\n", 100 * fa.rms, 100 * fa.max);
  return 0;
}
