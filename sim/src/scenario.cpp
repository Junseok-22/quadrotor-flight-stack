#include "qsim/scenario.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <utility>

namespace qsim {

namespace {

constexpr double kDeg = 180.0 / std::numbers::pi;

std::string fmt(const char* what, double value, const char* op, double limit) {
  char buf[128];
  std::snprintf(buf, sizeof buf, "%s %.3f %s %.3f", what, value, op, limit);
  return buf;
}

}  // namespace

const char* controller_name(Controller c) {
  switch (c) {
    case Controller::Attitude: return "attitude";
    case Controller::Cascaded: return "cascaded";
    case Controller::Geometric: return "geometric";
  }
  return "?";
}

std::vector<std::string> scenario_log_columns() {
  return {"t",    "x",     "y",   "z",    "xr", "yr", "zr",     "err", "tilt", "roll",
          "pitch", "yaw", "wind_x", "wind_y", "wind_z", "thrust", "sat", "wp", "rate"};
}

ScenarioResult run_scenario(const Scenario& s, CsvLogger* log, int log_every) {
  ScenarioResult r;
  r.name = s.name;
  r.controller = s.controller;
  r.seed = s.seed;

  ClosedLoopConfig cfg;
  cfg.controller = s.controller;
  cfg.ideal_sensors = s.ideal_sensors;
  cfg.seed = s.seed;
  ClosedLoop loop(cfg, s.plant);
  WindModel wind(s.wind, s.seed, cfg.dt);

  const bool mission = !s.waypoints.empty();
  const std::size_t n_wp = s.waypoints.size();
  std::size_t wp = 0;
  Vec3 seg_from = s.start_position;
  if (mission) {
    loop.set_reference(hold(s.waypoints[0].p, s.waypoints[0].yaw));
  } else {
    loop.set_reference(s.trajectory);
  }
  State& body = loop.state().body;
  if (!mission && s.start_on_trajectory) {
    loop.start_on_reference();
  } else {
    body.p = s.start_position;
    body.v = s.start_velocity;
    body.q = s.start_attitude.normalized();
    body.w = s.start_rate;
  }

  const int n = static_cast<int>(std::lround(s.duration / cfg.dt));
  double sq = 0.0;
  int n_scored = 0, n_sat = 0, i = 0;
  for (; i < n; ++i) {
    Environment env;
    env.wind_world = wind.step(loop.time(), body.p, body.v);
    r.max_wind = std::max(r.max_wind, env.wind_world.norm());
    loop.step(env);
    for (const float sf : loop.fdi().shortfall) r.fdi_peak_shortfall = std::max(r.fdi_peak_shortfall, double(sf));

    const double t = loop.time();
    const State& x = loop.state().body;
    if (!x.p.allFinite() || !x.v.allFinite() || !x.q.coeffs().allFinite() || !x.w.allFinite()) {
      r.failures.push_back("state is not finite at t = " + std::to_string(t));
      break;
    }
    // Score against the reference at the state's time (the controller saw the one at t - dt).
    const Vec3 p_ref = mission ? s.waypoints[std::min(wp, n_wp - 1)].p : s.trajectory(t).p;
    const double err = (x.p - p_ref).norm();
    const double tilt = std::acos(std::clamp((x.q * Vec3::UnitZ()).z(), -1.0, 1.0)) * kDeg;

    r.max_tilt_deg = std::max(r.max_tilt_deg, tilt);
    r.min_altitude = std::min(r.min_altitude, x.p.z());
    if (loop.mixer_saturated()) ++n_sat;
    if (t >= s.score_from - 1e-9) {
      sq += err * err;
      ++n_scored;
      r.max_err = std::max(r.max_err, err);
    }
    if (err > s.limits.settle_tol) r.settle_time = t;
    if (tilt >= 10.0 || x.w.norm() >= 0.5) r.recover_time = t;
    r.final_err = err;

    if (mission && wp < n_wp) {
      const Vec3 target = s.waypoints[wp].p, seg = target - seg_from;
      const double len = seg.norm();
      if (len > 1e-9) {
        const Vec3 d = seg / len, rel = x.p - seg_from;
        const double along = rel.dot(d);
        r.max_overshoot = std::max(r.max_overshoot, along - len);
        r.max_cross_track = std::max(r.max_cross_track, (rel - along * d).norm());
      }
      if ((x.p - target).norm() < s.accept_radius && x.v.norm() < s.accept_speed) {
        ++r.waypoints_reached;
        seg_from = target;
        if (++wp < n_wp) {
          loop.set_reference(hold(s.waypoints[wp].p, s.waypoints[wp].yaw));
        } else {
          r.mission_time = t;
        }
      }
    }

    if (log && i % log_every == 0) {
      const Vec3 e = quat::to_euler_zyx(x.q) * kDeg;
      const Vec3 rp = loop.reference().p;
      log->write({t, x.p.x(), x.p.y(), x.p.z(), rp.x(), rp.y(), rp.z(), err, tilt, e.x(), e.y(),
                  e.z(), env.wind_world.x(), env.wind_world.y(), env.wind_world.z(),
                  loop.thrust_command(), loop.mixer_saturated() ? 1.0 : 0.0,
                  static_cast<double>(wp), x.w.norm()});
    }
  }
  r.rms_err = n_scored > 0 ? std::sqrt(sq / n_scored) : 0.0;
  r.saturated_frac = static_cast<double>(n_sat) / std::max(i, 1);

  const Limits& L = s.limits;
  auto at_most = [&](const char* what, double v, double lim) {
    if (!(v <= lim)) r.failures.push_back(fmt(what, v, ">", lim));
  };
  at_most("rms_err", r.rms_err, L.rms_err);
  at_most("max_err", r.max_err, L.max_err);
  at_most("final_err", r.final_err, L.final_err);
  at_most("settle_time", r.settle_time, L.settle_time);
  at_most("max_tilt_deg", r.max_tilt_deg, L.max_tilt_deg);
  if (!(r.min_altitude >= L.min_altitude)) {
    r.failures.push_back(fmt("min_altitude", r.min_altitude, "<", L.min_altitude));
  }
  at_most("recover_time", r.recover_time, L.recover_time);
  if (mission) {
    if (wp < n_wp) {
      r.failures.push_back("mission incomplete: " + std::to_string(r.waypoints_reached) + "/" +
                           std::to_string(n_wp) + " waypoints");
    } else {
      at_most("mission_time", r.mission_time, L.mission_time);
    }
    at_most("max_overshoot", r.max_overshoot, L.max_overshoot);
    at_most("max_cross_track", r.max_cross_track, L.max_cross_track);
  }
  // No rotor fails in these scenarios: the failure detector must stay quiet through all of
  // them (turbulence, gusts, aggressive missions, payload, a thrown launch).
  if (loop.fdi().failed >= 0) {
    r.failures.push_back("false rotor-failure alarm (rotor " + std::to_string(loop.fdi().failed) + ")");
  }
  r.passed = r.failures.empty();
  return r;
}

// ---------------------------------------------------------------------------------------
// The gated scenario set. Limits sit ~25% above the worst case of a 50-seed Monte Carlo
// (qsim_scenarios --seeds 50, see docs/scenarios.md), so a controller regression fails CI
// while seed-to-seed noise does not. Tilt limits are a few degrees over the controllers'
// 45 deg setpoint limit: the attitude loop has to respect it.
// ---------------------------------------------------------------------------------------
namespace {

void add(std::vector<Scenario>& out, Scenario s, const Limits& cascaded, const Limits& geometric) {
  s.controller = Controller::Cascaded;
  s.limits = cascaded;
  out.push_back(s);
  s.controller = Controller::Geometric;
  s.limits = geometric;
  out.push_back(std::move(s));
}

}  // namespace

std::vector<Scenario> standard_scenarios() {
  std::vector<Scenario> out;
  const Vec3 c(0, 0, 10);

  {  // Hover in a steady 5 m/s wind with light Dryden turbulence.
    Scenario s;
    s.name = "hover_turbulence_light";
    s.description = "hover, 5 m/s mean wind + light Dryden turbulence (W20 = 15 kt)";
    s.duration = 35.0;
    s.score_from = 5.0;
    s.trajectory = hold(c);
    s.wind.mean = Vec3(4.0, 3.0, 0.0);
    s.wind.w20 = kW20Light;
    add(out, s, {.rms_err = 0.22, .max_err = 0.52, .max_tilt_deg = 40},
        {.rms_err = 0.23, .max_err = 0.50, .max_tilt_deg = 40});
  }
  {  // Hover in a 5 m/s mean wind with moderate turbulence (sigma_u = 2.9 m/s, L_u = 67 m).
     // With a higher mean the slow u component regularly exceeds the ~17 m/s the vehicle
     // can hold at its 45 deg tilt limit (8 m/s: 3/50 seeds blown > 1 m off); that is the
     // airframe's envelope, not a control result, so the gate stays inside it.
    Scenario s;
    s.name = "hover_turbulence_moderate";
    s.description = "hover, 5 m/s mean wind + moderate Dryden turbulence (W20 = 30 kt)";
    s.duration = 35.0;
    s.score_from = 5.0;
    s.trajectory = hold(c);
    s.wind.mean = Vec3(-3.0, 4.0, 0.0);
    s.wind.w20 = kW20Moderate;
    add(out, s, {.rms_err = 0.47, .max_err = 1.4, .max_tilt_deg = 50},
        {.rms_err = 0.50, .max_err = 1.9, .max_tilt_deg = 50});
  }
  {  // Strong steady wind, ramped in: needs ~0.75 g of integral action to hold position.
    Scenario s;
    s.name = "steady_wind_14ms";
    s.description = "hover, steady 14 m/s wind ramped in over 4 s (39 deg tilt to hold)";
    s.duration = 25.0;
    s.ideal_sensors = true;
    s.trajectory = hold(c);
    Gust ramp;
    ramp.rise = 4.0;
    ramp.hold = 1e9;
    ramp.amplitude = Vec3(14.0, 0.0, 0.0);
    s.wind.gusts.push_back(ramp);
    add(out, s, {.max_err = 1.6, .final_err = 0.02, .settle_time = 15.5, .max_tilt_deg = 45},
        {.max_err = 1.6, .final_err = 0.02, .settle_time = 15.5, .max_tilt_deg = 45});
  }
  {  // 1 - cosine gust from calm air.
    Scenario s;
    s.name = "gust_1cos";
    s.description = "hover, 10 m/s 1-cosine side gust (0.5 s rise, 3 s hold)";
    s.duration = 12.0;
    s.trajectory = hold(c);
    Gust g;
    g.t_start = 2.0;
    g.rise = 0.5;
    g.hold = 3.0;
    g.amplitude = Vec3(0.0, 10.0, 0.0);
    s.wind.gusts.push_back(g);
    // The 16 cm left 6 s after the gust is the integrator's slow pole (-0.32 rad/s).
    add(out, s, {.max_err = 1.15, .final_err = 0.20, .max_tilt_deg = 40},
        {.max_err = 1.3, .final_err = 0.20, .max_tilt_deg = 45});
  }
  {  // Figure-8 in wind. (The 4.5 s lap already needs 40 of the 45 deg tilt budget in calm
     // air, see test_position.cpp; with gusts on top it is tilt-saturated by design.)
    Scenario s;
    s.name = "figure8_turbulence";
    s.description = "figure-8, 6 s lap (3 m/s, 25 deg tilt), 3 m/s wind + light turbulence";
    s.duration = 18.0;
    s.score_from = 2.0;
    s.trajectory = figure8(c, 2.0, 1.0, 6.0);
    s.wind.mean = Vec3(3.0, 0.0, 0.0);
    s.wind.w20 = kW20Light;
    add(out, s, {.rms_err = 0.39, .max_err = 0.90, .max_tilt_deg = 46},
        {.rms_err = 0.45, .max_err = 0.95, .max_tilt_deg = 46});
  }
  // Aggressive waypoint box: 10 m hops (6 m/s, 45 deg tilt), 5 m climbs and descents, a
  // 90 deg heading step at every waypoint. No trajectory generation: each waypoint is a
  // setpoint step, so the controllers' saturation handling does all the work.
  const double q = std::numbers::pi / 2;
  const std::vector<Waypoint> box = {{Vec3(10, 0, 10), q},
                                     {Vec3(10, 10, 15), 2 * q},
                                     {Vec3(0, 10, 5), -q},
                                     {Vec3(0, 0, 10), 0.0}};
  {
    Scenario s;
    s.name = "waypoints_aggressive";
    s.description = "waypoint box, 10 m hops + 5 m climbs/descents + 90 deg yaw steps, calm air";
    s.duration = 30.0;
    s.waypoints = box;
    s.start_position = c;
    add(out, s,
        {.final_err = 0.05, .max_tilt_deg = 49, .min_altitude = 4.7, .mission_time = 17,
         .max_overshoot = 0.10, .max_cross_track = 1.0},
        {.final_err = 0.05, .max_tilt_deg = 49, .min_altitude = 4.7, .mission_time = 21,
         .max_overshoot = 0.10, .max_cross_track = 1.9});
  }
  {
    Scenario s;
    s.name = "waypoints_wind_gust";
    s.description = "waypoint box in 5 m/s wind + light turbulence + 8 m/s gust mid-mission";
    s.duration = 40.0;
    s.waypoints = box;
    s.start_position = c;
    s.wind.mean = Vec3(0.0, -5.0, 0.0);
    s.wind.w20 = kW20Light;
    Gust g;
    g.t_start = 6.0;
    g.rise = 0.5;
    g.hold = 2.0;
    g.amplitude = Vec3(8.0, 0.0, 0.0);
    s.wind.gusts.push_back(g);
    add(out, s,
        {.final_err = 0.20, .max_tilt_deg = 50, .min_altitude = 4.6, .mission_time = 29,
         .max_overshoot = 0.30, .max_cross_track = 3.3},
        {.final_err = 0.22, .max_tilt_deg = 50, .min_altitude = 4.6, .mission_time = 32,
         .max_overshoot = 0.95, .max_cross_track = 3.0});
  }
  {  // Unmodelled payload: the plant is 40% heavier (and its inertia 40% larger).
    Scenario s;
    s.name = "payload_plus40";
    s.description = "figure-8, 8 s lap, with an unmodelled +40% mass and inertia";
    s.duration = 24.0;
    s.score_from = 4.0;
    s.trajectory = figure8(c, 2.0, 1.0, 8.0);
    s.plant.body.mass *= 1.4;
    s.plant.body.inertia *= 1.4;
    add(out, s, {.rms_err = 0.30, .max_err = 0.43, .max_tilt_deg = 25, .min_altitude = 9.2},
        {.rms_err = 0.40, .max_err = 0.58, .max_tilt_deg = 25, .min_altitude = 9.2});
  }
  {  // Hand-launch: thrown past inverted-ish and tumbling; must right itself and hold.
    Scenario s;
    s.name = "throw_recovery";
    s.description = "released at 120 deg tilt, tumbling at 8 rad/s, moving 3 m/s";
    s.duration = 8.0;
    s.trajectory = hold(c);
    s.start_on_trajectory = false;
    s.start_position = c;
    s.start_velocity = Vec3(2.0, -1.0, 2.0);
    s.start_attitude = Quat(Eigen::AngleAxisd(120.0 / kDeg, Vec3(1, 0.5, 0).normalized()));
    s.start_rate = Vec3(6.0, -4.0, 3.5);
    add(out, s,
        {.final_err = 0.12, .max_tilt_deg = 180, .min_altitude = 9.0, .recover_time = 2.0},
        {.final_err = 0.10, .max_tilt_deg = 180, .min_altitude = 5.8, .recover_time = 4.4});
  }
  return out;
}

}  // namespace qsim
