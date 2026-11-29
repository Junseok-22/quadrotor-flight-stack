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
