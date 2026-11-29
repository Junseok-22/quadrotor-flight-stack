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
