# Scenario tests

Closed-loop flights of the C controllers in the nonlinear sim under wind, turbulence, gusts, aggressive waypoint missions, an unmodelled payload, and a thrown launch. Each scenario has pass/fail limits, and both controllers (cascaded PID and geometric SE(3)) fly every one.

One table, `standard_scenarios()` in [scenario.cpp](../sim/src/scenario.cpp), drives both gates:
- **Unit tests.** [test_scenarios.cpp](../sim/test/test_scenarios.cpp) runs every scenario for both controllers at seed 1. This runs in both CI jobs, including the sanitizer build.
- **Monte Carlo.** The release CI job runs `qsim_scenarios --seeds 50` against the same limits and fails if any of the 900 flights fails. The table it prints goes to the job summary.

Limits sit about 25% above the worst case over the 50 seeds. That way a controller regression fails CI, but seed-to-seed noise doesn't. Every flight uses the full sensor noise model (except `steady_wind_14ms`) with a fresh noise and turbulence seed. Position, velocity and attitude come from ground truth here, to isolate the controllers; body rates come from the gyro model. Flight on the EKF's estimate is studied separately ([ekf.md](ekf.md#flying-on-the-estimate), [failures.md](failures.md)). The rotor-failure detector runs in every flight and must stay quiet: a false alarm fails the flight, and the report shows the detector's peak reading per scenario ([failures.md](failures.md#rotor-failure-detection)).

```bash
build/sim/qsim_scenarios                     # seed 1, markdown table, exit 1 on failure
build/sim/qsim_scenarios --seeds 50          # Monte Carlo (~25 s)
build/sim/qsim_scenarios --filter throw --first-seed 39 --log-dir logs/
python3 scripts/plot_scenarios.py logs/ scenarios.png
```

## Wind model
[wind.hpp](../sim/include/qsim/wind.hpp): the wind at the vehicle is a steady mean wind, plus Dryden turbulence, plus discrete gusts. Rotor and airframe drag act on the airspeed.

- **Turbulence** follows the MIL-F-8785C Dryden model, low-altitude form. At 10 m with moderate intensity (W20 = 30 kt) that gives σ_u = σ_v = 2.9 m/s, σ_w = 1.5 m/s, L_u = 67 m and L_w = 10 m.
- **Time scales.** The components are shaped in mean-wind axes with frozen-turbulence time scales T = L/V. So the along-wind component wanders slowly, with T ≈ 13 s at 5 m/s.
- **Discretization.** u is an exact Gauss-Markov process. v and w realize the second-order Dryden filter. All three start from their stationary distribution, so there's no spin-up transient.
- **Tests.** [test_wind.cpp](../sim/test/test_wind.cpp) checks:
  - the variance and the autocorrelation at lags T and 2T against the analytic spectrum (measured variance ratios 1.02, 0.98 and 1.00)
  - stationarity at t = 0
  - the MIL-spec scale formulas
- **Gusts** use the MIL-F-8785C "1 − cosine" shape: ramp up, hold, then ramp down.

## Scenarios

| Scenario | What it flies |
|---|---|
| `hover_turbulence_light` | hover, 5 m/s mean wind + light turbulence (W20 = 15 kt) |
| `hover_turbulence_moderate` | hover, 5 m/s mean wind + moderate turbulence (W20 = 30 kt) |
| `steady_wind_14ms` | hover while a 14 m/s wind ramps in over 4 s (39° of tilt to hold) |
| `gust_1cos` | hover, 10 m/s 1 − cosine side gust: 0.5 s rise, 3 s hold |
| `figure8_turbulence` | figure-8, 6 s lap (3 m/s, 25° tilt), 3 m/s wind + light turbulence |
| `waypoints_aggressive` | waypoint box: 10 m hops at 6 m/s and 45° tilt, 5 m climbs and descents, 90° heading step at every waypoint. Calm air. |
| `waypoints_wind_gust` | the same box in 5 m/s wind + light turbulence, with an 8 m/s gust mid-mission |
| `payload_plus40` | figure-8 (8 s lap) with an unmodelled +40% mass and inertia |
| `throw_recovery` | released at 120° tilt, tumbling at 8 rad/s, moving 3 m/s; must right itself and hold position |

The waypoint missions are setpoint steps, with no trajectory generation (minimum-snap trajectories are in [trajectory.md](trajectory.md)). A waypoint counts as reached within 0.3 m and below 0.5 m/s. That makes them a test of how each controller handles saturation: velocity limits, the tilt limit, the mixer, and integrator anti-windup.

## Results (50 seeds)

| Scenario | Controller | RMS err p50 / worst | Max err p50 / worst | Other |
|---|---|---|---|---|
| hover, light turbulence | cascaded | 11.7 / 17.8 cm | 22.5 / 41.2 cm | |
| | geometric | 12.0 / 18.0 cm | 23.7 / 38.5 cm | |
| hover, moderate turbulence | cascaded | 23.2 / 37.4 cm | 46.2 / 109 cm | peak wind 16.6 m/s |
| | geometric | 24.0 / 39.4 cm | 48.8 / 152 cm | |
| steady 14 m/s wind | cascaded | | 124 cm (during ramp) | **0.1 cm** final, within 10 cm by 12.5 s |
| | geometric | | 125 cm | 0.1 cm final |
| 10 m/s gust | cascaded | | 91 cm | 16 cm, 6 s after the gust |
| | geometric | | 104 cm | 15 cm |
| figure-8 in turbulence | cascaded | 16.3 / 30.9 cm | 31.8 / 70.5 cm | |
| | geometric | 22.5 / 36.2 cm | 43.3 / 75.6 cm | |
| aggressive waypoints | cascaded | | | **13.8 s** mission, 0 overshoot, 0.80 m cross-track, 45.2° max tilt |
| | geometric | | | 16.6 s, 0 overshoot, 1.49 m cross-track, 46.4° |
| waypoints, wind + gust | cascaded | | | 22.9 s, 0.22 m overshoot, 2.6 m cross-track |
| | geometric | | | 25.6 s, 0.74 m overshoot, 2.3 m cross-track |
| +40% payload | cascaded | 23.8 cm | 34.0 cm | |
| | geometric | 31.6 cm | 45.8 cm | |
| throw recovery | cascaded | | | **upright in 1.6 s**, 0.7 m altitude lost |
| | geometric | | | upright in 3.5 s, 3.3 m altitude lost |

All 900 flights pass. Cells without p50 / worst show the worst case over the 50 seeds.

![scenarios](plots/scenarios.png)

## What the scenarios found
The first run of the suite exposed four problems in the controllers. All four are fixed, and the first three are now caught by a scenario if they come back (checked by reverting each fix):

| Problem | Symptom | Fix | Guarded by |
|---|---|---|---|
| Velocity-integrator clamp of 0.3 g | Can't hold position in steady wind above ~7.5 m/s or with more than +30% payload. `steady_wind_14ms` ended 1.22 m downwind. | Clamp raised to 0.8 g. Windup is already handled by conditional integration, so the clamp is only an outer bound. Steady wind up to ~15 m/s now gives zero steady-state error. | `steady_wind_14ms` (final error < 2 cm) |
| Heading change bent the tilt | 90° heading steps during waypoint hops overshot the 45° tilt limit, reaching 56°. The quaternion attitude P mixed the large yaw error into the tilt correction, and the yaw rate clamp (86°/s vs 220°/s) then bent the rotation off its shortest path. | Tilt before heading (as in PX4): correct the thrust axis by the shortest rotation, and add only part of the heading error, with the yaw gain compensated so the small-signal loop is unchanged. Max tilt: 45.2°. | `waypoints_*` (tilt ≤ 49°/50°) |
| Per-axis velocity clamp | The horizontal (6 m/s) and vertical (3 m/s) clamps were applied separately. On a diagonal hop the velocity setpoint stopped pointing at the waypoint, and the path bowed 1.52 m off the line. | Scale the whole velocity setpoint vector, keeping its direction. Cross-track: 0.80 m. | `waypoints_aggressive` (cross-track ≤ 1 m) |
| Mixer at near-zero thrust | In a fast descent the collective drops to its floor. Rotors clipped at zero thrust, and roll/pitch torque was lost. | Priority roll/pitch > collective > yaw: raise the collective just enough to fit the roll/pitch differential. The measured effect is small, about 0.4 m less altitude lost in the geometric throw recovery and about 1° less peak tilt. | unit tests only |

The geometric controller also had no speed limit at all, so a 10 m position error demanded 10 m/s. It now applies the same velocity limit through position-error saturation (`v_d = v_ref − (k_x/k_v)·e_x`, limited). This keeps its translational law identical to the cascaded one even under saturation, and a unit test with every limit active checks that.

## Envelope, not control
A hover in 8 m/s mean wind with moderate turbulence fails a 1 m limit for 3 of 50 seeds with the cascaded controller (5 of 50 with the geometric one). The worst seed is blown 7.6 m off. The cause is the airframe, not the controller:
- **The vehicle's wind limit.** At its 45° tilt limit it can hold about 17 m/s.
- **What the slow turbulence does.** The along-wind component (T ≈ 8 s) sometimes stays above that for several seconds.
- **What the logs show.** During those stretches, tilt sits at the limit the whole time, and the vehicle flies back to its hold point once the wind drops.

The gated scenario therefore uses a 5 m/s mean. For the same reason, turbulence runs on the 6 s figure-8: the 4.5 s lap already needs 40° of the 45° tilt budget in calm air.

## Known limitations
- **Slow integrator tail.** The position loop's slowest pole is the velocity integrator, at −0.32 rad/s (τ ≈ 3 s). After a gust it leaves a decaying offset: 16 cm, 6 s after the gust ends. Raising Ki would speed it up at the cost of overshoot on setpoint steps. A wind estimate fed forward would fix both.
- **Unmodelled payload is a feed-forward problem.** With +40% mass, the trajectory's acceleration feed-forward `m·a_ref` is 29% short, and the integrator can't follow a sinusoid. Tracking degrades to 24 cm RMS, almost all of it horizontal lag, but stays stable. Altitude holds: the mean offset is 2 cm, because the integrator now has the authority to carry the extra weight.
- **Waypoint paths bow.** Without a trajectory, vertical motion (thrust, instant) leads horizontal motion (tilt, slower), so diagonal hops bow by up to 0.8 m. The geometric controller bows more (1.5 m) because its attitude loop is slower. Minimum-snap trajectories will replace the setpoint steps.
- **No ground or estimator yet.** There's no ground contact model, and attitude and position come from truth.
