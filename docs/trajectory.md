# Minimum-snap trajectories

The ground plans a smooth trajectory through waypoints ([`min_snap.hpp`](../sim/include/qsim/min_snap.hpp)) and uploads it to the flight controller as polynomial segments. The vehicle evaluates position, velocity and acceleration for its position loop ([`qr_traj.h`](../control/include/qr_traj.h), plain C, shared by the firmware and the simulator), and flies it from the moment of arming, relative to home.

![min snap](plots/min_snap.png)

## The problem
A quadrotor's position is differentially flat. Thrust and attitude follow from the acceleration, and body rates from the jerk, so a smooth reference means smooth commands. Minimizing snap, the fourth derivative, keeps the rotor commands smooth too (Mellinger & Kumar, 2011).

Per axis, segment *i* is a 7th-order polynomial in normalized time τ = (t − tᵢ)/Tᵢ ∈ [0, 1]: p(τ) = Σ c_k τ^k. The planner minimizes `Σᵢ ∫ (d⁴p/dt⁴)² dt`, which for each segment is `Tᵢ⁻⁷ Σⱼₖ cⱼ cₖ aⱼ aₖ / (j + k − 7)`, with `a_k = k!/(k−4)!`. It does this subject to:
- **Waypoints:** the trajectory passes through every waypoint, at both ends of every segment.
- **Continuity:** velocity, acceleration, jerk and snap are continuous at every interior waypoint, as derivatives in real time (each divided by Tᵢ^d).
- **Ends:** the ends are at rest (velocity, acceleration and jerk zero). A periodic trajectory instead keeps the same continuity across the wrap, from the last waypoint back to the first.

That's a QP with equality constraints only, so it has an exact solution: one KKT system, `[Q Aᵀ; A 0][c; λ] = [0; b]`, per axis.

**Speed and acceleration limits.** The segment times start from distance divided by a nominal speed. They then all scale by one factor s. In normalized time, a uniform scaling multiplies every constraint row by a power of s, and the cost by s⁻⁷. So the optimal coefficients don't change, velocity scales by exactly 1/s, and acceleration by exactly 1/s². One evaluation of the plan therefore gives the smallest s that meets both limits, with one of them binding. A unit test checks the coefficients are unchanged and the limits are met exactly. The plan doesn't use general inequality constraints such as corridors or per-segment limits. Those would need a QP solver (OSQP); it isn't a dependency of this repository yet.

## Checks
[`test_min_snap.cpp`](../sim/test/test_min_snap.cpp):
- **Optimality:** between two points at rest, the solution is the known closed form, the 7th-order smoothstep `35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷`, to 1e-8.
- **Constraints:** every waypoint is passed to 1e-9 m. The ends are at rest. Derivatives up to snap are continuous at every knot, and across the wrap of a periodic plan.
- **Time scaling:** the coefficients are unchanged, the limits are met, and one of them binds.
- **Vehicle evaluator:** the vehicle's single-precision evaluator matches the planner to 0.2 mm, 2 mm/s and 2 cm/s², across the periodic wrap.
- **Flight:** the vehicle tracks a planned figure-8.

## The figure-8
Eight waypoints sampled on the project's 2 × 1 m lemniscate, as a periodic plan at a nominal 1.5 m/s, limited to 1.6 m/s and 2.5 m/s² per axis ([`qsim_min_snap`](../sim/apps/qsim_min_snap.cpp)):
- **Lap:** 8.27 s. The time scale is 1.07, and the speed limit binds.
- **Planned peaks:** 1.60 m/s and 2.42 m/s².
- **Path:** the plan passes every waypoint, and is up to 17.5 cm off the lemniscate between them. It's the smoothest curve through those points, not a fit to that curve.

| Flown by the cascaded controller (3 laps, from 2 s) | RMS error | Max error |
|---|---|---|
| Minimum-snap figure-8, true state | **5.9 cm** | 9.9 cm |
| The analytic lemniscate, 8 s lap, true state | 6.4 cm | 9.4 cm |
| Minimum-snap figure-8, **on the EKF's estimate** (30 seeds × 60 s): control error | 9.3 cm | – |
| Minimum-snap figure-8, on the estimate: total error from the launch point | 0.51 m (the GPS drift's change) | – |

On the estimate, the closed-loop NEES is 16.1 (band 13.1–17.0 for 30 seeds), and the largest tilt is 16.7°.

## The uplink
A `TRAJ` message ([bridge_proto.h](../firmware/lib/bridge/bridge_proto.h)) carries one segment: index, count, flags (periodic), duration, and 3 × 8 coefficients. Positions are relative to the trajectory's start point, and the vehicle adds its home.
- **Sending:** in the loop, `qsim_hil` sends the plan before the first step, one segment per millisecond of virtual time, while the firmware's side of the link is silent. It used to send them during pre-flight, each right behind a SENSOR frame. Then a segment was still arriving when the firmware sent its MOTOR reply, and in Renode a transmit that starts during reception costs a received byte ([hil.md](hil.md)). One CI run lost two segments to CRC errors, the firmware rightly discarded the incomplete plan, and it hovered at home while its twin flew the figure-8.
- **Receiving:** the firmware's bridge task assembles the segments in the buffer the position loop isn't reading, then publishes it with one index store. A 1.6 kB copy through a queue would sit in a kernel critical section and hold off the bridge's own receive interrupt. Malformed or out-of-order segments drop the upload, and are counted.
- **Flying:** at arming, the position loop starts flying `home + p(t)`, with the plan's velocity and acceleration as feed-forward. Time counts from arming, in the simulation's time.

The `figure8_est` HIL scenario flies one lap this way on the firmware's own EKF, beside the in-process twin flying the same plan through the same C evaluator. In CI:
- **Upload:** all 8 segments arrived ("trajectories 1/0 bad"), and 10275 of 10275 frames were answered.
- **Firmware vs twin:** the firmware flew within **1.9 cm** of its twin.
- **Error from the launch point:** 26 cm for the firmware, 25.7 cm for the twin. That's mostly the navigation error both share ([hil.md](hil.md)).

## Run it
```bash
build/sim/qsim_min_snap --csv trace.csv && python3 scripts/plot_min_snap.py trace.csv min_snap.png
build/sim/qsim_ekf_flight --trajectory minsnap --seeds 30       # on the estimate
scripts/run_hil.sh -- --scenario figure8_est --check              # uploaded to the firmware, in the loop
```
