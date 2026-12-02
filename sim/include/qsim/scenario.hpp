#pragma once
// Scenario tests: closed-loop flights with the C controllers under wind, turbulence,
// gusts, aggressive waypoint missions, payload changes and large initial upsets, each
// with pass/fail limits. One table (standard_scenarios) drives both the GTest suite that
// gates CI and qsim_scenarios (markdown report, Monte Carlo over seeds, CSV logs).
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "qsim/closed_loop.hpp"
#include "qsim/csv_logger.hpp"
#include "qsim/wind.hpp"

namespace qsim {

struct Waypoint {
  Vec3 p;
  double yaw = 0.0;
};

// Pass/fail thresholds. Unset (infinite) limits are reported but not gated.
struct Limits {
  static constexpr double kNone = std::numeric_limits<double>::infinity();
  double rms_err = kNone;          // position error RMS over the scored window [m]
  double max_err = kNone;          // position error max over the scored window [m]
  double final_err = kNone;        // position error at the end of the run [m]
  double settle_time = kNone;      // last time the error exceeded settle_tol [s]
  double settle_tol = 0.10;        // [m]
  double max_tilt_deg = 60.0;      // must stay below [deg]
  double min_altitude = 2.0;       // world z must stay above [m]
  double mission_time = kNone;     // waypoint mission: last waypoint reached by [s]
  double max_overshoot = kNone;    // past a waypoint, along its segment [m]
  double max_cross_track = kNone;  // off the straight segment between waypoints [m]
  double recover_time = kNone;     // upright (tilt < 10 deg, |w| < 0.5 rad/s) for good by [s]
};

struct Scenario {
  std::string name;
  std::string description;
  Controller controller = Controller::Cascaded;
  double duration = 20.0;  // [s]
  double score_from = 0.0; // error metrics (rms/max) start here [s]
  bool ideal_sensors = false;
  std::uint64_t seed = 1;  // sensor noise and turbulence
  QuadParams plant;        // the vehicle flown; the controller keeps its design model
  WindParams wind;

  // Reference: a trajectory, or (when `waypoints` is non-empty) a waypoint mission that
  // moves to the next setpoint once within accept_radius and slower than accept_speed.
  RefFn trajectory;
  bool start_on_trajectory = true;
  std::vector<Waypoint> waypoints;
  double accept_radius = 0.3;  // [m]
  double accept_speed = 0.5;   // [m/s]

  // Initial state when not starting on the trajectory.
  Vec3 start_position = Vec3(0, 0, 10);
  Vec3 start_velocity = Vec3::Zero();
  Quat start_attitude = Quat::Identity();
  Vec3 start_rate = Vec3::Zero();  // body [rad/s]

  Limits limits;
};

struct ScenarioResult {
  std::string name;
  Controller controller = Controller::Cascaded;
  std::uint64_t seed = 0;
  bool passed = true;
  std::vector<std::string> failures;

  double rms_err = 0.0, max_err = 0.0, final_err = 0.0, settle_time = 0.0;
  double max_tilt_deg = 0.0;
  double min_altitude = std::numeric_limits<double>::infinity();
  double mission_time = std::numeric_limits<double>::quiet_NaN();  // NaN: not a mission
  int waypoints_reached = 0;
  double max_overshoot = 0.0, max_cross_track = 0.0;
  double recover_time = 0.0;
  double saturated_frac = 0.0;  // ticks with the mixer saturated
  double max_wind = 0.0;        // peak air speed at the vehicle [m/s]
  double fdi_peak_shortfall = 0.0;  // largest per-rotor thrust shortfall the detector saw [N]
};

const char* controller_name(Controller c);

// Fly the scenario. With a logger, every `log_every`-th tick is written (columns in
// scenario_log_columns()).
ScenarioResult run_scenario(const Scenario& s, CsvLogger* log = nullptr, int log_every = 10);
std::vector<std::string> scenario_log_columns();

// The CI-gated set: every scenario for the cascaded and the geometric controller.
std::vector<Scenario> standard_scenarios();

}  // namespace qsim
