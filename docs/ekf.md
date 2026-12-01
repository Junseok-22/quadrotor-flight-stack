# Error-state EKF

The estimator is an error-state extended Kalman filter (ES-EKF) in the style of Solà, *Quaternion kinematics for the error-state Kalman filter* (2017), and of PX4's EKF2:
- **The IMU drives the prediction.** It isn't modelled as a measurement.
- **A nominal state is integrated with the full nonlinear kinematics.**
- **A small error state carries the covariance.** Attitude error lives in a 3-vector, so the covariance never has to represent a unit quaternion's constraint.

This page derives the prediction step: the mechanization, the error dynamics, and their discretization. It also checks what the derivation promises: that IMU dead reckoning drifts exactly as the covariance says it will. Measurement updates (GPS, barometer, magnetometer) come next.

Code: [estimation/](../estimation/), [`qr_ekf.h`](../estimation/include/qr_ekf.h). It's plain C11 in single precision, with fixed 15×15 arrays and no heap, like the controllers. The simulator runs exactly the code the STM32 will.

## State
Frames follow [conventions.md](conventions.md): world ENU with gravity `−g e_z`, body FLU, and Hamilton quaternions rotating body to world.

| Nominal state | | Error state δx (15) | |
|---|---|---|---|
| p | position, world | δp | `p_true = p + δp` |
| v | velocity, world | δv | `v_true = v + δv` |
| q | attitude, body → world | δθ | `q_true = q ⊗ exp(δθ)`. **Body frame** (local error). |
| b_a | accelerometer bias | δb_a | `b_a,true = b_a + δb_a` |
| b_g | gyro bias | δb_g | `b_g,true = b_g + δb_g` |

The IMU measures `ω_m = ω + b_g + n_g` and `f_m = Rᵀ(a + g e_z) + b_a + n_a`. Here `f_m` is the specific force, which is what an accelerometer senses. The biases are random walks: `ḃ_a = n_ba`, `ḃ_g = n_bg`.

## Nominal kinematics
```
ṗ = v
v̇ = R (f_m − b_a) − g e_z
q̇ = ½ q ⊗ [0, ω_m − b_g]
ḃ_a = ḃ_g = 0
```

### Discrete mechanization
Each 1 kHz IMU sample closes an interval. The step uses the samples at both ends: (`ω₀`, `f₀`) at the start and (`ω₁`, `f₁`) at the end, both bias-corrected. The state is always at the latest sample's time, so the trapezoid adds no delay.

- **Attitude:** `θ = ½(ω₀ + ω₁) Δt + (Δt²/12) ω₀ × ω₁`, then `q₁ = q₀ ⊗ exp(θ)`. The cross term is the second-order *coning* correction (Bortz/Savage). The rotation axis moves during the interval, and averaging the rates alone misses that.
- **Velocity and position:** `a₀ = R₀ f₀ − g e_z` and `a₁ = R₁ f₁ − g e_z`. The world acceleration is taken as linear over the interval, so that
  - `v₁ = v₀ + ½(a₀ + a₁) Δt` (exact)
  - `p₁ = p₀ + v₀ Δt + Δt²(a₀/3 + a₁/6)` (exact)

## Error-state dynamics
Subtract the nominal from the true kinematics and keep the first-order terms.

**Attitude.** Write `q_true = q ⊗ exp(δθ)`, so `R_true ≈ R (I + [δθ]×)`, and differentiate both sides of `q̇_true = ½ q_true ⊗ [0, ω_true]`, with `ω_true = ω_m − b_g − δb_g − n_g`:
```
δθ̇ = −[ω_m − b_g]× δθ − δb_g − n_g
```
An error that is fixed in the world appears to rotate backwards in the turning body frame. That gives the first term. The bias and noise integrate straight into attitude.

**Velocity.** Write `v̇_true = R (I + [δθ]×)(f_m − b_a − δb_a − n_a) − g e_z` and subtract `v̇`. Drop products of small terms, and use `[δθ]× f = −[f]× δθ`:
```
δv̇ = −R [f_m − b_a]× δθ − R δb_a − R n_a
```
**This is the term that makes IMU dead reckoning diverge.** A tilt error δθ turns the large specific force (≈ g in hover) sideways. That's an acceleration error of `g δθ`.

**Position and biases.**
```
δṗ = δv
δḃ_a = n_ba
δḃ_g = n_bg
```

## Discretization
**Transition matrix Φ.** The interval's transition `δx₁ = Φ δx₀ + w` is integrated over the interval in closed form to second order in Δt. In the notation used below:
- `s̄ = ½(R₀f₀ + R₁f₁)` is the mean specific force in the world frame.
- `R̄ = ½(R₀ + R₁)`.
- `A = [s̄]× R₀`. This is the velocity block written for an attitude error taken at the start of the interval: `R [f]× δθ = [R f]× R δθ`, and `R δθ` is the same error expressed in the world frame, where it stays fixed.

| Φ block | from δp | from δv | from δθ | from δb_a | from δb_g |
|---|---|---|---|---|---|
| **δp** | I | I Δt | −½ A Δt² | −½ R̄ Δt² | 0 |
| **δv** | | I | −A Δt | −R̄ Δt | ½ A Δt² |
| **δθ** | | | exp(−[θ]×) = R(θ)ᵀ | | −I Δt |
| **δb_a** | | | | I | |
| **δb_g** | | | | | I |

The `½ A Δt²` term from gyro bias to velocity comes from `δθ(τ) ≈ δθ₀ − δb_g τ` acting inside the velocity term.

**Process noise.** The process noise is diagonal, from the continuous densities (`σ_d = N/√Δt` per sample):

| Block | Q_d | Value at 1 kHz |
|---|---|---|
| δv | `N_a² Δt` | (5.9e-5 m/s)² |
| δθ | `N_g² Δt` | (5.9e-6 rad)² |
| δb_a | `σ_ba² Δt` (bias random walk) | (1.9e-4 m/s²)² |
| δb_g | `σ_bg² Δt` | (1.2e-6 rad/s)² |
| δp | `N_a² Δt³/3`, ~1e-15 m², so it's left out | – |

The samples at the interval ends each count half. Every sample therefore enters the velocity integral with total weight Δt, and over many steps the noise variance is `N_a² Δt` per step, as the table says.

**Covariance update.** `P ← Φ P Φᵀ + Q_d`, symmetrized. The cost is 2·15³ multiply-adds per step at 1 kHz. Whether the STM32 can afford that, or should propagate the covariance at a lower rate, is a firmware question for later.

**After a measurement update (next).** The correction `δx̂` is injected into the nominal state (`q ← q ⊗ exp(δθ̂)`, everything else added). The error state is then reset to zero, with `P ← G P Gᵀ` and `G = blockdiag(I, I, I − ½[δθ̂]×, I, I)`.

## Expected drift without updates
For a level, hovering vehicle (`R ≈ I`, `f ≈ g e_z`) the error dynamics decouple, and each error source has a closed form, per horizontal axis:

| Source | Position error, 1 σ, per horizontal axis | At 10 s, this IMU |
|---|---|---|
| gyro turn-on bias σ_bg0 = 0.005 rad/s | `g σ_bg0 t³/6`: the tilt grows linearly, and `g · tilt` is integrated twice | **8.17 m** |
| accelerometer turn-on bias σ_ba0 = 0.05 m/s² | `σ_ba0 t²/2` | 2.50 m |
| initial tilt 1 mrad | `g θ₀ t²/2` | 0.49 m |
| accelerometer bias random walk | `σ_ba √(t⁵/20)` | 0.42 m |
| gyro white noise | `g N_g √(t⁵/20)` | 0.13 m |
| initial velocity 1 cm/s | `σ_v0 t` | 0.10 m |
| gyro bias random walk | `g σ_bg √(t⁷/252)` | 0.08 m |
| accelerometer white noise | `N_a √(t³/3)` | 0.03 m |
| **total** (root-sum-square) | | **8.57 m per axis, 12.1 m horizontal** |

Vertically only the accelerometer terms remain: 2.54 m at 10 s.

**The gyro bias dominates, by a wide margin.** A 0.3 °/s gyro bias outweighs every other term after a second or two, which is why the updates (GPS, and the accelerometer's view of gravity through them) must estimate the gyro bias. Accelerometer noise, the number on the datasheet's front page, barely matters.

## Validation
**Unit tests** ([`test_qr_ekf.cpp`](../estimation/test/test_qr_ekf.cpp)) cover the mechanization and Φ against exact answers:
- **Mechanization:**
  - hovering stays put to 0.1 mm over 10 s
  - an unmodelled accelerometer bias drifts as `b t²/2`, and a gyro bias as `g(bt − sin bt)/b²`, both to 0.1%
  - a 4.5 m/s circle with the nose on the velocity, integrated from exact IMU samples, closes to 1 cm after 10 s
  - 10 s of coning motion ends within 0.2 mrad of a 10 µs double-precision reference
- **Φ against the nonlinear propagation:** 20 random states. Each is perturbed by δx, both copies are propagated for 0.2 s through aggressive motion, and the final difference is compared with the product of the Φs. They agree to 0.2%. Flipping the sign of the attitude-to-velocity block, or transposing the attitude block, fails this test.
- **Covariance against its closed forms:** one noise source at a time, the covariance growth matches `N_a² t`, `N_a² t³/3`, `g² N_g² t³/3` and the bias terms above, to 0.1–0.2%.

**Monte Carlo against the simulator's IMU model** ([`qsim_ekf_drift`](../sim/apps/qsim_ekf_drift.cpp); CI gate in [`test_ekf_propagation.cpp`](../sim/test/test_ekf_propagation.cpp)):
- The truth flight is flown once by the cascaded C controller: a hover, and a 2 × 1 m figure-8.
- 100 independent IMU realizations then each drive their own filter. Each realization has its own white noise, turn-on biases and bias random walks.
- Each filter starts from the truth, perturbed by draws from its own initial covariance (1 cm, 1 cm/s, 1 mrad, plus the turn-on bias spreads).
- No measurement updates.

![ekf drift](plots/ekf_drift.png)

| Hover, IMU model as is | 1 s | 5 s | 10 s | 30 s |
|---|---|---|---|---|
| Horizontal position, actual RMS / filter σ | 4.5 / 4.3 cm | 1.79 / 1.71 m | 12.6 / 12.1 m | 320 / 313 m |
| Vertical position | 2.9 / 2.9 cm | 0.67 / 0.63 m | 2.68 / 2.56 m | 31.2 / 33.4 m |
| Tilt | 0.42 / 0.41° | 2.06 / 2.03° | 4.11 / 4.05° | 12.4 / 12.1° |
| Yaw | 0.30 / 0.29° | 1.51 / 1.43° | 3.02 / 2.87° | 9.1 / 8.6° |
| Average NEES, 15 states (band 13.9–16.1) | 15.3 | 16.9 | 34.6 | 578 |
| Average NEES, position / velocity / attitude (band 2.5–3.5) | 3.2 / 3.4 / 3.1 | 3.4 / 3.3 / 3.2 | 3.3 / 3.3 / 3.2 | 4.3 / 7.0 / 3.2 |

**Results:**
- **The drift is what the derivation predicts.** At 10 s the filter's σ is 12.1 m horizontal and 2.56 m vertical, and the closed-form budget above gives 12.1 m and 2.54 m. The actual error over 100 runs is within 5% of σ on every block, on the hover and the figure-8. With 400 runs the block NEES comes out at 3.06 / 3.03 / 2.87, all inside the band. At 100 runs the slight excess is sampling noise from the shared bias draws.
- **The full 15-state NEES is the most sensitive check, and it shows where the linearization stops holding.** With this IMU's 0.3 °/s turn-on gyro bias, the attitude error reaches 2° at 5 s and 12° at 30 s, and the full NEES leaves its band after about 5 s.
  - The block NEES holds until about 15 s. The vertical error outgrows the linear budget only after that, through `g(1 − cos θ)`.
  - The cause isn't the filter's precision. A double-precision covariance propagated alongside shows the same thing. Without updates, the covariance becomes nearly singular, because position is almost a deterministic function of gyro bias (`g b_g t³/6`). Second-order errors land in exactly those thin directions first.
  - With a ten times smaller gyro bias (tilt error < 1.3° after 30 s), the full NEES stays at 15.3–16.1 for the whole 30 s, and the vertical σ matches the closed form exactly. CI gates both regimes.
  - Measurement updates keep attitude errors far below this in flight.
- **Single precision is enough for the propagation.** The float covariance stays within 7×10⁻⁴ of the double-precision reference on every diagonal element over 30 s.
- **IMU dead reckoning alone is useless after a few seconds:** 1.8 m at 5 s, 12 m at 10 s. That's the case for the measurement updates.

## Run it
```bash
cmake --build build --target qsim_ekf_drift qr_ekf_tests qsim_tests
build/estimation/qr_ekf_tests                               # mechanization, Phi, covariance
build/sim/qsim_tests --gtest_filter='EkfPropagation*'       # Monte Carlo gate (40 runs, 10 s)
build/sim/qsim_ekf_drift --csv hover.csv                    # the 100-run, 30 s study
build/sim/qsim_ekf_drift --gyro-bias 0.0005 --csv low.csv   # the linear regime
build/sim/qsim_ekf_drift --trajectory figure8
python3 scripts/plot_ekf_drift.py hover.csv low.csv docs/plots/ekf_drift.png
```
