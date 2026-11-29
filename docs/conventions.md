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
