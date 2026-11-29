# Conventions

## Frames
- **World:** ENU. x east, y north, z up. Gravity is `[0, 0, -g]`.
- **Body:** FLU. x forward, y left, z up. Rotor thrust acts along body +z.

## Attitude
- Quaternions use the Hamilton convention, stored `[w, x, y, z]` in the state vector.
- `q` is body → world: `v_world = q * v_body`, `R = R(q)`.
- Kinematics: `q_dot = 1/2 * q ⊗ [0, ω_b]`, with ω_b the body angular rate.
- `exp(r)` maps a rotation vector (axis × angle) to a unit quaternion. `log` is its inverse and returns an angle in [0, π].

## Rigid-body state
`x = [p(3), v(3), q(4), ω(3)]`, 13 elements:

| Symbol | Meaning | Frame | Units |
|---|---|---|---|
| p | position | world | m |
| v | velocity | world | m/s |
| q | attitude | body → world | – |
| ω | angular rate | body | rad/s |

Dynamics:
```
p_dot = v
v_dot = (R F_b + F_w) / m − g e_z
q_dot = 1/2 q ⊗ [0, ω]
ω_dot = J⁻¹ (τ_b − ω × J ω)
```

## Integration
Classic RK4 on the 13-element vector at a fixed step, with inputs held constant over the step (zero-order hold). The quaternion is re-normalized after each step. RK4 is 4th-order accurate, and normalizing doesn't change the order; `Rk4.FourthOrderConvergence` checks this.

## Quadrotor model
Rotor layout (X configuration, body FLU, viewed from above):

| Rotor | Position | Spin |
|---|---|---|
| 0 | front-left | CW |
| 1 | front-right | CCW |
| 2 | rear-right | CW |
| 3 | rear-left | CCW |

The spin directions match PX4's quad-X.

- **Rotor thrust:** `f_i = k_f ω_i²` along body +z.
- **Rotor drag torque:** `k_m ω_i²`. A CCW rotor pushes `−k_m ω_i²` about body z onto the airframe.
- **Allocation:** `[T, τx, τy, τz]ᵀ = A f`. Column i of A is `[1, y_i, −x_i, −s_i k_m/k_f]`, where s_i = +1 for CCW. The mixer inverts A and clips each rotor's thrust to `[0, k_f ω_max²]`.
- **Motor lag:** `ω̇_i = (ω_cmd,i − ω_i) / τ_m`. The rotor speeds are part of the RK4 state (17 elements total).
- **Drag:** computed from the velocity relative to the air in the body frame, `v_r = Rᵀ(v − v_wind)`. It's `−D v_r − c‖v_r‖v_r` (linear rotor drag plus quadratic airframe drag), plus rotational damping `−k_ω ω`.

Default parameters (a 1 kg, 340 mm quad):

| Parameter | Value |
|---|---|
| mass | 1.0 kg |
| J | diag(0.0082, 0.0082, 0.0149) kg m² |
| arm length | 0.17 m |
| k_f | 6.8e-6 N/(rad/s)² |
| k_m | 1.1e-7 N m/(rad/s)² |
| τ_m | 30 ms |
| ω_max | 1100 rad/s (thrust-to-weight 3.4) |
| hover ω | 600.45 rad/s |

## Sensors
Everything runs off one 1 kHz sim tick. Each sensor runs at an integer divisor of that rate and has its own seeded random stream, so runs are reproducible.

| Sensor | Rate | Measures | Error model |
|---|---|---|---|
| Gyro | 1 kHz | ω_b | white 1.87e-4 rad/s/√Hz · bias RW 3.88e-5 rad/s²/√Hz · turn-on bias 0.005 rad/s · ±2000 °/s clip |
| Accel | 1 kHz | specific force `Rᵀ(a + g e_z)` | white 1.86e-3 m/s²/√Hz · bias RW 6e-3 m/s³/√Hz · turn-on bias 0.05 m/s² · ±16 g clip |
| Baro | 50 Hz | ISA pressure → altitude | white 0.1 m · Gauss-Markov drift σ 0.3 m, τ 100 s |
| Mag | 100 Hz | `Rᵀ B_w` + hard iron | white 0.4 µT, `B_w = [0, 22, −42]` µT ENU |
| GPS | 10 Hz | ENU position and velocity | 100 ms latency · position: white (0.2, 0.2, 0.4) m + Gauss-Markov (0.8, 0.8, 1.5) m, τ 60 s · velocity white (0.05, 0.05, 0.1) m/s |

How each error turns into per-sample noise:
- **White noise:** a noise density becomes a per-sample standard deviation `σ = density / √dt`.
- **Bias random walk:** `b ← b + rw·√dt·N(0,1)`.
- **Gauss-Markov:** `e ← a·e + σ√(1−a²)·N(0,1)`, with `a = e^(−dt/τ)`.

GPS positions are in the local ENU frame, not latitude/longitude.
