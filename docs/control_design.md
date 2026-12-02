# Attitude Control Design

The rate and attitude loops are designed in MATLAB, using a model linearized at hover. To regenerate everything:

```matlab
cd matlab; design_attitude
```

This prints the derived equations of motion, tunes all six loops, and checks them against the specs. It fails if any spec is missed. It writes:
- the plots in [docs/control/](control/)
- the [margins table](control/margins.md)
- a 10° roll step reference for checking the C port
- the gain header [control/include/qr_ctrl_gains.h](../control/include/qr_ctrl_gains.h)

## Model
[matlab/derive_eom.m](../matlab/derive_eom.m) derives the nonlinear 16-state model symbolically:
- position and velocity
- ZYX Euler angles
- body rates
- four rotor speeds, each with first-order lag

It linearizes this model at hover with `jacobian`, then checks that each axis reduces to the plant used for design:

```
torque τ → body rate ω:   G(s) = (1/J) · 1/(s + k_ω/J) · 1/(τ_m s + 1)
body rate → angle:        1/s
tilt → horizontal accel:  ∂v̇x/∂θ = g,  ∂v̇y/∂φ = −g
```

Here τ_m = 30 ms (motor lag) and k_ω is rotational drag. The loop model also includes:
- a first-order 100 Hz gyro low-pass filter
- a 1.5-sample delay per loop: half a sample for the zero-order hold, plus one sample of compute latency. That's 1.5 ms at 1 kHz and 6 ms at 250 Hz.

## Loop structure
```
angle_ref ─► [P, 250 Hz] ─► ω_ref ─► [PID, 1 kHz] ─► α ─► ×J ─► τ ─► mixer ─► motors
              ▲                        ▲ D on filtered gyro
              └── attitude             └── gyro (100 Hz LPF)
```
- **Normalized rate gains.** The rate PID outputs angular acceleration, and the torque command is J·α. The gains therefore don't depend on inertia.
- **Derivative on measurement.** The D term acts on the measured rate, so a setpoint step doesn't cause a derivative kick.
- **No D term on yaw.** The yaw rate loop is PI only. Yaw torque comes from rotor drag and is about 7× weaker than roll torque, so its bandwidth is kept low.

## Design choices
Gains come from `pidtune`, given a target crossover frequency and a 60° phase-margin target. Two constraints shaped the final numbers.

**1. Actuator saturation sets the bandwidth.** The first attempt used a 60 rad/s rate crossover and a 15 rad/s attitude crossover. A 10° roll step then demanded 1.61 N·m. With collective thrust held at hover, the motors can give at most 1.18 N·m. The P attitude loop turns a step into an instant jump in rate setpoint, and the large rate gain multiplies that jump into torque. Lowering the crossovers to 40 and 10 rad/s brings the peak down to 48% of the available torque.

**2. The D-term filter must be implementable.** `pidtune` picked a derivative filter time of Tf = 0.15 ms, a cutoff around 1 kHz, which is above the loop's 500 Hz Nyquist frequency. On real gyro noise that's just noise amplification. Tf is floored at an 80 Hz cutoff (2.4 ms). All margins are computed on the controller as actually implemented, after that change.

The rate loop is also checked in discrete time: a Tustin-discretized controller and filter, a zero-order-hold plant, and z⁻¹ compute delay. The discrete margins match the continuous ones to within 0.1 dB.

## Results
Specs: phase margin ≥ 45°, gain margin ≥ 6 dB, sensitivity peak M_s ≤ 2.0, and a 10° step must stay under 80% of the available torque.

| Loop | ω_c [rad/s] | PM | GM | M_s |
|---|---|---|---|---|
| roll/pitch rate | 40 | 69° | 20.6 dB | 1.20 |
| yaw rate | 12 | 60° | 28.0 dB | 1.30 |
| roll/pitch attitude | 10 | 64° | 13.1 dB | 1.52 |
| yaw attitude | 2.5 | 81° | 19.6 dB | 1.21 |

Response to a 10° roll step:
- rise time: 118 ms
- overshoot: 3%
- 2% settling time: 562 ms
- peak torque: 0.56 N·m

The full numbers are in [control/margins.md](control/margins.md).

![attitude step](control/attitude_step.png)
![rate loop bode](control/rate_loop_bode.png)

## Keeping model and gains in sync
The generated header records the vehicle parameters the gains were designed for. [sim/test/test_design_params.cpp](../sim/test/test_design_params.cpp) fails in CI if the C++ sim's parameters drift from them. If you change the vehicle, rerun the design.

## C implementation
[control/](../control/) holds the flight controller as a plain C11 library. It's the same source in the sim and on the STM32F4.
- **[qr_ctrl.h](../control/include/qr_ctrl.h) / [qr_ctrl.c](../control/src/qr_ctrl.c)** contain:
  - a gyro low-pass filter
  - the rate PID
  - the quaternion attitude P controller
  - the X-quad mixer
- **No heap, no stdio, single precision only, fixed step.** The caller owns all state in a `qr_ctrl_t` struct.
- **Discretization matches the MATLAB check.** The gyro low-pass, the trapezoidal integrator, and the filtered derivative all use Tustin.
- **Anti-windup:** the integrator is clamped, and it holds whenever integrating would push a saturated output further into saturation.
- **Attitude error:** `q_e = conj(q) ⊗ q_d`, and the rate setpoint is `k ⊙ 2·sign(q_e.w)·q_e.xyz`. For small errors this is the body-frame rotation vector, which is what the linear design assumed. Rates are limited to 220°/s for roll/pitch and 86°/s for yaw.
- **Tilt before heading** (as in PX4). `q_d` is the setpoint with only a fraction `w = Kp_yaw/Kp_roll` of its heading error: first the shortest rotation that puts the thrust axis where it should be, then `w·ψ` about it. The yaw gain is divided by `w`, so the small-signal loop is unchanged. Without this, a 90° heading change during a hop bent the thrust axis off its path once the much lower yaw rate limit clamped, and tilt overshot the 45° limit to 56° (found by the [scenario suite](scenarios.md)).
- **Mixer:** it uses the closed-form inverse of the allocation matrix. Its rows are orthogonal, so no matrix inverse is needed at runtime. When a rotor would leave its range, the priority is roll/pitch, then collective thrust, then yaw: the collective is shifted just enough to fit the roll/pitch differential (so attitude authority survives a fast descent at near-zero thrust), and yaw is scaled into whatever headroom is left.

The CI `firmware` job cross-compiles the library for the Cortex-M4F with `-Wdouble-promotion -Wfloat-conversion -Werror`. [scripts/check_embedded.sh](../scripts/check_embedded.sh) then fails the build if the library references the heap, stdio, or any double-precision routine (`__aeabi_d*` soft-float or double libm). Current size at `-Os`, with the cascaded position controller, the geometric controller, the trajectory evaluator and the rotor-failure detector included: **7.5 KB of code, 0 B data/bss**.

## Validation in the nonlinear sim
`qsim::ClosedLoop` runs the C controller against the 17-state nonlinear sim with the sensor models. The timing mirrors what the design assumed:
- **Rate loop:** a rotor command takes effect one tick after its gyro sample.
- **Attitude loop:** a rate setpoint takes effect one attitude period after its attitude sample.

Attitude comes from ground truth until the EKF exists.

| Scenario | Result |
|---|---|
| 10° roll step vs MATLAB reference | **0.061° RMS error**, 0.21° max; peak torque within 10% |
| 10° roll step, full sensor noise | visually identical (plot below) |
| Hover with noisy gyro + bias, 5 s | roll/pitch within 0.08° |
| 45° roll step | rate-limited at 220°/s, no overshoot, settles to 45.00° |
| 10° yaw step | settles to within 0.04°, no roll/pitch coupling |

Every row except the noisy roll step is a test in [sim/test/test_closed_loop.cpp](../sim/test/test_closed_loop.cpp). The thresholds are: RMS < 0.1°, max < 0.3°, hover < 0.5°, 45° overshoot < 10%, and yaw within 0.5° by 3 s.

![step comparison](plots/step_compare.png)

## Position control: cascaded PID vs geometric SE(3)
Two position controllers live in the C library. Both run their position loops at 50 Hz and share the mixer.

**Cascaded** ([qr_pos.h](../control/include/qr_pos.h)). Velocity setpoint `v_sp = v_ref + Kp·e`, limited to 6 m/s horizontal and 3 m/s vertical by scaling the whole vector, so it keeps pointing at the target. Acceleration `a = a_ref + Kv·(v_sp − v) + Ki·∫(v_sp − v)`. The desired force is `F = m(a + g e₃)`, with tilt (45°) and thrust limits, and the integrator holds while the force is limited. Its clamp is 0.8 g, enough for ~15 m/s of steady wind or a +80% payload. The attitude setpoint has body z along F at the reference heading, and it feeds the attitude/rate loops above. The collective thrust is F projected onto the current body z axis.

**Geometric** ([qr_geom.h](../control/include/qr_geom.h)). Lee, Leok and McClamroch's SE(3) tracking controller (CDC 2010), adapted to ENU/FLU:
- **Force:** the same tilt and thrust limits as the cascaded controller.
- **Desired attitude:** R_d is built from the force direction and the reference heading.
- **Torque law at 1 kHz:** `M = −k_R e_R − k_Ω e_Ω + Ω×JΩ − J(Ω̂RᵀR_dΩ_d − RᵀR_dΩ̇_d)`.
- **Feed-forward:** Ω_d and Ω̇_d come from differential flatness. They're computed by central differences of the reference's flat attitude ([trajectory.cpp](../sim/src/trajectory.cpp)).

### Making the comparison fair
**Same translational law.** The geometric controller uses `k_x = m·Kv·Kp`, `k_v = m·Kv`, and an integral on `v_d − v` with `v_d = v_ref − (k_x/k_v)·e_x`, which is the cascaded loop's own velocity setpoint. `v_d` gets the same limits (position-error saturation), so a 10 m waypoint hop doesn't build up an unbounded speed. With these gains the two translational laws are identical for any state, saturated or not. Two unit tests feed both controllers the same state sequence, one starting 2 m off the reference and one 20 m off with every limit active, and check that the desired forces agree. Any difference in tracking therefore comes from the attitude layer:

| | Cascaded | Geometric |
|---|---|---|
| Attitude | quaternion P (250 Hz) → rate PID with filtered D (1 kHz) | SO(3) PD torque law (1 kHz) |
| Feed-forward | acceleration only | acceleration, plus Ω_d and Ω̇_d (also run without) |

**Geometric attitude gains** come from the MATLAB script, which uses the same plant, delays, gyro filter and margin specs as the cascaded loops. `pidtune` reached PM 54° by putting the PD zero k_R/k_Ω at 0.35 rad/s, which leaves almost no attitude stiffness. Instead, the zero is pinned at ω_c/4 with ω_c = 15 rad/s, giving PM 49° and GM 25 dB.

### Results
Measured in the nonlinear sim with ideal sensors. With the full noise model, hover holds within 3 mm for cascaded and 8 mm for geometric, and the slow figure-8 results change by less than 1 mm. Reproduce with `scripts/plot_tracking.py`.

| Controller | Figure-8 RMS / max (8 s lap, ~15° tilt) | Fast figure-8 RMS / max (4.5 s lap, ~40° tilt) | 2 m step overshoot | 5 cm settling |
|---|---|---|---|---|
| cascaded PID | **6.1 / 9.4 cm** | **15.9 / 26.2 cm** | 0.1% | **2.25 s** |
| geometric SE(3) | 11.3 / 17.3 cm | 17.3 / 27.9 cm | 0.5% | 3.15 s |
| geometric, no rate feed-forward | 12.2 / 18.2 cm | 87.1 / 159 cm | 0.5% | 3.15 s |

![tracking comparison](plots/tracking_compare.png)

### What the comparison shows
- **On this vehicle the cascaded controller wins, and the reason is actuator lag.** Lee's law assumes torque is applied instantly. Here the motors have a 30 ms lag, so a PD torque law runs out of phase margin early. At 45° PM its attitude tracking bandwidth is set by the PD zero, about 4 rad/s. The cascaded rate PID's derivative on rate acts as angular-acceleration feedback, a second source of phase lead, which supports an attitude loop about 2.5× faster at the same margins. With identical translational laws, that bandwidth is the whole difference: 2× the error on the slow figure-8, and a slower step.
- **Flatness feed-forward is what makes the geometric controller competitive.** On the aggressive figure-8 it comes within 1.4 cm RMS of the cascaded controller. Without the Ω_d / Ω̇_d terms its error grows 5×, to 87 cm RMS.
- **Large-angle recovery doesn't favour it either.** The cascaded controller already uses a quaternion attitude error, so neither relies on small-angle Euler angles. In the [scenario suite](scenarios.md)'s throw (released at 120° tilt, tumbling at 8 rad/s) the cascaded controller is upright in 1.6 s and loses 0.7 m; the geometric one takes 3.5 s and loses 3.3 m (worst case over 50 seeds). Its error `e_R` scales with sin θ, so it weakens past 90°, and the 4 rad/s bandwidth applies here too.
- **Likely next steps for the geometric controller:**
  - run its attitude error into the same inner rate loop: geometric outer loops plus a rate PID, which is roughly PX4's structure
  - add motor-lag compensation to the torque feed-forward

### Two mistakes caught along the way
1. **Position integral form.** My first gain matching integrated the position error, `k_i∫e_x`, which is Lee and Goodarzi's form. That's equivalent to the cascaded velocity-error integral only when starting on the reference. On a 2 m step it wound up during the transit and overshot 25%. An independent linear model reproduced the overshoot for *both* integral forms, which pointed at the integrator rather than the attitude layer. Switching to the cascaded form brought the overshoot down to 0.5%.
2. **Propagating R_d between position updates.** I tried advancing R_d by Ω_d between the 50 Hz updates. It didn't help (RMS rose 0.5 cm), so it was removed. A tilt-error log showed the real cause: the attitude bandwidth described above.
