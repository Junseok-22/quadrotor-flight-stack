# Failures

How the vehicle and its estimator behave when something breaks, each case with pass/fail limits in CI ([`failures.hpp`](../sim/include/qsim/failures.hpp), [`test_failures.cpp`](../sim/test/test_failures.cpp); `qsim_failures` prints the table into the CI job summary):
- **A rotor fails:** its loss must be detected and isolated in time, never falsely. Checked in the simulator, and on the firmware in the loop.
- **The GPS goes:** an outage is flown through on dead reckoning, and its return is taken back.
- **The filter is wrong when the GPS returns:** a GPS lock-out has to be recovered.
- **A gust hits** while flying on the estimate.

![failures](plots/failures.png)

## Rotor failure detection
[`qr_fdi.h`](../control/include/qr_fdi.h), in plain C beside the controllers. It runs in `ClosedLoop` and in the firmware's rate task.

**How it works.** The detector runs the vehicle's rotational model on what the vehicle commands:
- a first-order motor lag from command to rotor speed
- thrust and drag torque through the rotor geometry, plus rotational damping
- Euler's equation

Over a 30 ms window it compares the change in body rate the gyro measured with the change the model predicts. The difference, as an average torque, is what the rotors failed to deliver. A gyro bias cancels in the difference, so the raw gyro will do.

**Isolation.** A thrust shortfall Δf on rotor i leaves the residual −Δf·[yᵢ, −xᵢ, −sᵢ k_m/k_f]. Each rotor's signature points a different way: its roll, pitch and yaw signs. The residual is matched against all four. A rotor is declared failed when one signature explains the residual:
- cosine ≥ 0.95
- shortfall ≥ 0.5 N, a fifth of a rotor's hover thrust
- both for 10 samples running

The declaration is latched.

| Rotor failure (cascaded controller, full sensor noise, worst of 10 seeds) | Declared | Latency | Detector's peak while healthy |
|---|---|---|---|
| Each rotor dead, hover (4 cases) | the right rotor, every time | **15–17 ms** | 0.06 N |
| Rear-right at 50%, figure-8 | right | 23 ms | 0.06 N |
| Front-right at 70%, hover | right | 31 ms | 0.06 N |

**False alarms.** The detector also runs through every standard scenario, and stays quiet. The scenario Monte Carlo (9 scenarios × 2 controllers × 50 seeds, [scenarios.md](scenarios.md)) gates no alarm in all 900 flights, and reports the detector's peak reading per scenario. The worst is **0.11 N**, in the thrown launch at 130° of tilt and the +40% payload: a 4.5× margin under the threshold. The detector knows the design model, not the plant flown, so the payload case is a real model error.

**On the firmware.** In the loop, the detector runs in the rate task. It's fed the command the plant flies over each step, which is the one sent with the previous frame. A detection sets a flag in the `MOTOR` frame. While the vehicle is held before a flight (the estimated scenarios' pre-flight phase), the commands don't move it, so the detector waits and starts clean at arming, as the in-process twin does. The first version ran through that phase and raised false alarms in both estimated scenarios. The `rotor_fail` HIL scenario kills the rear-right rotor in a noisy hover: the firmware declares rotor 2 after **17 ms, the same as its in-process twin**. Every other HIL scenario fails on any flag (a false alarm).

**Not here: flying on three rotors.** Keeping control after losing a rotor means giving up yaw and spinning about a tilted axis (Mueller & D'Andrea, 2014): a different controller. The detector reports. After a total failure the vehicle tumbles, so the scenarios gate the detection only.

## GPS outage
**What happens.** The EKF dead-reckons on IMU, barometer and magnetometer. Its biases were estimated while the GPS was there, so the drift is far smaller than from a cold start ([ekf.md](ekf.md)). The honest check is the drift *over* the outage against the uncertainty the filter *added* over it: |e(t₁) − e(t₀)| / √(σ²(t₁) − σ²(t₀)), horizontally. (The error and σ before the outage include the GPS's slow drift, which neither side changes.)

| Flying on the EKF, 10 seeds | Drift over the outage / its predicted σ | Max error | Settled, after | GPS resets | Max tilt |
|---|---|---|---|---|---|
| GPS outage 10 s, hover | ≤ **1.6** | 2.1 m | 0.86 m | 0 | 28° |
| GPS outage 10 s, minimum-snap figure-8 | ≤ 1.5 | 2.0 m | 0.99 m | 0 | 37° |

The drift stays inside the filter's own prediction, so the returning fixes pass the 5σ gate and are fused: no reset needed.

**The return is abrupt.** The estimate moves by up to about 2 m within a few fixes, and the vehicle flies back at up to 37° of tilt. An autopilot would rate-limit the reference after a large correction; this one doesn't yet. The tilt is gated (≤ 40°), so it can't grow unnoticed.

## GPS lock-out recovery
**The failure mode.** A confident filter that is wrong, and a gate that therefore rejects every fix, would never recover. The first version of the estimated flight did exactly that, after a start that jumped from rest to 1.6 m/s ([ekf.md](ekf.md#flying-on-the-estimate)).

**The remedy.** The EKF counts fixes in a row with a position component gated out. After 5 of them (0.5 s), it believes the GPS again: position and velocity are reset to the fix, with the fix's uncertainty and no correlations. The history ring moves with them ([`qr_ekf_update_gps`](../estimation/include/qr_ekf.h)).

**The test.** The accelerometer bias jumps by 0.4 m/s² as a 6 s outage begins. That's a fault the filter's model doesn't have, so dead reckoning drifts 7 m, **17σ** beyond what the filter predicts. When the GPS returns, the gate rejects its fixes. After 0.5 s the filter resets, the vehicle flies back, and it settles within 0.96 m. One reset in most seeds; two when the bias error, not yet relearned, pushes the estimate out again. The 7 m return happens at the controller's 45° tilt limit.

## Gust on the estimate
An 8 m/s 1-cosine side gust (0.5 s rise, 2 s hold) during the minimum-snap figure-8, flown on the EKF: at most 1.28 m from the reference, with 33° of tilt. No GPS reset, and no rotor-failure alarm. The wind isn't in the EKF's model, but the IMU measures the acceleration it causes.

## Run it
```bash
build/sim/qsim_failures --seeds 10 --log-dir logs/ && python3 scripts/plot_failures.py logs/ failures.png
build/sim/qsim_tests --gtest_filter='*Failure*'
scripts/run_hil.sh -- --scenario rotor_fail --check       # the firmware's detector, in the loop
```
