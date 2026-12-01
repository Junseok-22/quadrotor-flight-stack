# Error-state EKF

The estimator is an error-state extended Kalman filter (ES-EKF) in the style of Solà, *Quaternion kinematics for the error-state Kalman filter* (2017), and of PX4's EKF2:
- **The IMU drives the prediction.** It isn't modelled as a measurement.
- **A nominal state is integrated with the full nonlinear kinematics.**
- **A small error state carries the covariance.** Attitude error lives in a 3-vector, so the covariance never has to represent a unit quaternion's constraint.

This page covers:
- the derivation of the prediction step: mechanization, error dynamics, discretization
- a check that IMU dead reckoning drifts exactly as the covariance says it will
- the measurement updates: GPS with its latency, barometer, magnetometer
- the slow sensor drifts that have to be in the state for the filter to stay honest
- accuracy and consistency against the simulator's sensor models

Code: [estimation/](../estimation/), [`qr_ekf.h`](../estimation/include/qr_ekf.h). It's plain C11 in single precision, with fixed 19×19 arrays and no heap, like the controllers. The simulator runs exactly the code the STM32 will.

## State
Frames follow [conventions.md](conventions.md): world ENU with gravity `−g e_z`, body FLU, and Hamilton quaternions rotating body to world.

| Nominal state | | Error state δx (15) | |
|---|---|---|---|
| p | position, world | δp | `p_true = p + δp` |
| v | velocity, world | δv | `v_true = v + δv` |
| q | attitude, body → world | δθ | `q_true = q ⊗ exp(δθ)`. **Body frame** (local error). |
| b_a | accelerometer bias | δb_a | `b_a,true = b_a + δb_a` |
| b_g | gyro bias | δb_g | `b_g,true = b_g + δb_g` |
| d_g | GPS position error (slow drift), world | δd_g | `d_g,true = d_g + δd_g` |
| d_b | barometer altitude error (slow drift) | δd_b | `d_b,true = d_b + δd_b` |

That's 19 error states. The last four are why the filter is consistent ([below](#why-the-drifts-are-states)).

The IMU measures `ω_m = ω + b_g + n_g` and `f_m = Rᵀ(a + g e_z) + b_a + n_a`. Here `f_m` is the specific force, which is what an accelerometer senses. The biases are random walks: `ḃ_a = n_ba`, `ḃ_g = n_bg`. The two drifts are first-order Gauss-Markov processes, `ḋ = −d/τ + w`, as in the sensor models ([conventions.md](conventions.md#sensors)).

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

The `½ A Δt²` term from gyro bias to velocity comes from `δθ(τ) ≈ δθ₀ − δb_g τ` acting inside the velocity term. Each drift state decays: `Φ = e^(−Δt/τ)`.

**Process noise.** The process noise is diagonal, from the continuous densities (`σ_d = N/√Δt` per sample):

| Block | Q_d | Value at 1 kHz |
|---|---|---|
| δv | `N_a² Δt` | (5.9e-5 m/s)² |
| δθ | `N_g² Δt` | (5.9e-6 rad)² |
| δb_a | `σ_ba² Δt` (bias random walk) | (1.9e-4 m/s²)² |
| δb_g | `σ_bg² Δt` | (1.2e-6 rad/s)² |
| δp | `N_a² Δt³/3`, ~1e-15 m², so it's left out | – |
| δd_g, δd_b | `σ²(1 − e^(−2Δt/τ))` (keeps the stationary spread σ) | – |

The samples at the interval ends each count half. Every sample therefore enters the velocity integral with total weight Δt, and over many steps the noise variance is `N_a² Δt` per step, as the table says.

**Covariance update.** `P ← Φ P Φᵀ + Q_d`, symmetrized. The cost is 2·19³ multiply-adds per step at 1 kHz. Whether the STM32 can afford that, or should propagate the covariance at a lower rate, is a firmware question for later.

## Measurement updates
| Sensor | Rate | Model `z = h(x) + n` | Rows of H (non-zero) |
|---|---|---|---|
| GPS position | 10 Hz, 100 ms old | `p(t−τ) + d_g + n` | `δp: I`, `δv: −τ I`, `δθ: ½τ² R[f]×`, `δb_a: ½τ² R`, `δd_g: I` |
| GPS velocity | 10 Hz, 100 ms old | `v(t−τ) + n` | `δv: I`, `δθ: τ R[f]×`, `δb_a: τ R` |
| barometer | 50 Hz | `p_z + d_b + n` | `δp_z: 1`, `δd_b: 1` |
| magnetometer | 100 Hz | `Rᵀ m_w + n` | `δθ: [Rᵀ m_w]×` |

**Magnetometer row.** `R_trueᵀ m = (I − [δθ]×) Rᵀ m = Rᵀ m + [Rᵀ m]× δθ`. One field vector constrains two attitude angles. Heading comes from its horizontal part, and the accelerometer, through the GPS velocity, pins the tilt.

**Latency.** A GPS fix arrives 100 ms after the moment it describes, while the vehicle may be doing 5 m/s. The filter keeps a 256-sample ring of its past nominal position and velocity. Each update shifts the whole ring by the correction, so the ring always says where the filter *now* thinks the vehicle was. The innovation compares the fix with that past state. The rows map today's error back to then through the error dynamics: `δv_then ≈ δv_now + τ(R[f]×δθ + R δb_a)`, and `δp_then ≈ δp_now − τ δv_now + ½τ²(…)`.

The `τ R[f]×` terms mattered. Without them the velocity block's NEES sat at 3.32 instead of 3.0 (a 10% overconfidence in velocity). With them it's 3.03. A unit test checks that an exact 100 ms-old fix of a vehicle doing 5 m/s doesn't move the estimate. Comparing against the current state instead would drag it back 0.5 m.

**Sequential scalar updates.** The measurement noise is diagonal, so each component is fused on its own: `S = h P hᵀ + r`, `K = P hᵀ / S`, `P ← P − K h P`. This is exact for independent noise, needs no matrix inverse, and costs O(n²) per component. The error-state estimate accumulates across the components of one sensor, and each later component's innovation is taken against it.

**Innovation gate.** A component with `|innovation| > 5 √S` is rejected and counted. On in-model noise that happens about twice in 2.5 million components.

**Injection and reset.** The correction `δx̂` is injected into the nominal state: `q ← q ⊗ exp(δθ̂)`, and everything else is added. The error state is then reset to zero, with `P ← G P Gᵀ` and `G = I − ½[δθ̂]×` on the attitude block (Solà 2017, §7.2). The reset rotates the attitude covariance into the corrected frame.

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

## Validation of the prediction
**Unit tests** ([`test_qr_ekf.cpp`](../estimation/test/test_qr_ekf.cpp)) cover the mechanization and Φ against exact answers:
- **Mechanization:**
  - hovering stays put to 0.1 mm over 10 s
  - an unmodelled accelerometer bias drifts as `b t²/2`, and a gyro bias as `g(bt − sin bt)/b²`, both to 0.1%
  - a 4.5 m/s circle with the nose on the velocity, integrated from exact IMU samples, closes to 1 cm after 10 s
  - 10 s of coning motion ends within 0.2 mrad of a 10 µs double-precision reference
- **Φ against the nonlinear propagation:** 20 random states. Each is perturbed by δx, both copies are propagated for 0.2 s through aggressive motion, and the final difference is compared with the product of the Φs. They agree to 0.2%. Flipping the sign of the attitude-to-velocity block, or transposing the attitude block, fails this test.
- **Covariance against its closed forms:** one noise source at a time, the covariance growth matches `N_a² t`, `N_a² t³/3`, `g² N_g² t³/3` and the bias terms above, to 0.1–0.2%.

**Monte Carlo against the simulator's IMU model** (the 15 vehicle states; the drift states play no part without updates) ([`qsim_ekf_drift`](../sim/apps/qsim_ekf_drift.cpp); CI gate in [`test_ekf_propagation.cpp`](../sim/test/test_ekf_propagation.cpp)):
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

## The full filter against the sensor models
**Setup** ([`qsim_ekf_run`](../sim/apps/qsim_ekf_run.cpp); CI gate in [`test_ekf_updates.cpp`](../sim/test/test_ekf_updates.cpp)):
- The truth flight is a 60 s figure-8, flown by the cascaded C controller.
- 100 independent realizations of every sensor model: IMU, GPS, barometer and magnetometer, with their noise, turn-on biases, random walks, drifts and the GPS latency.
- Each filter starts from a draw of its initial covariance: 1 m, 0.2 m/s, 1° of tilt, 6° of heading, the turn-on bias spreads, and the drifts' stationary spreads.

![ekf run](plots/ekf_run.png)

| Figure-8, RMS of 100 runs: actual / filter σ | 1 s | 10 s | 60 s |
|---|---|---|---|
| Horizontal position | 0.88 / 0.88 m | 0.88 / 0.87 m | 0.81 / 0.78 m |
| Vertical position | 0.33 / 0.28 m | 0.31 / 0.28 m | 0.28 / 0.27 m |
| Velocity | 4.9 / 5.4 cm/s | 3.4 / 3.2 cm/s | 2.9 / 3.1 cm/s |
| Tilt | 0.28 / 0.28° | 0.13 / 0.13° | 0.10 / 0.10° |
| Yaw | 1.05 / 1.03° | 0.25 / 0.25° | 0.16 / 0.16° |
| Gyro bias, 3D (turn-on 0.50 °/s) | 0.36 / 0.35 °/s | 0.038 / 0.036 °/s | 0.013 / 0.014 °/s |
| Accelerometer bias, 3D (turn-on 0.089 m/s²) | 0.072 / 0.074 m/s² | 0.024 / 0.025 m/s² | 0.022 / 0.022 m/s² |
| Average NEES, 19 states (95% band 17.8–20.2) | 18.0 | 19.5 | 18.2 |

| RMSE from 10 s to 60 s | EKF | Raw sensor |
|---|---|---|
| Horizontal position | **0.84 m** | GPS 1.22 m |
| Vertical position | **0.29 m** | GPS 1.56 m, barometer 0.32 m |
| Velocity | 3.2 cm/s | – |
| Tilt / yaw | 0.11° / 0.18° | – |
| Gyro / accelerometer bias | 0.018 °/s / 0.023 m/s² | – |

**Consistency.** From 10 s on, the average NEES is 19.26 for all 19 states, 15.26 for the 15 vehicle states, and 3.27 / 3.03 / 2.96 for position, velocity and attitude. Each is inside its 95% band 97%, 98% and 96% of the time (blocks counted together). The hover gives the same: 98% inside.

**What limits position.** Absolute position can't be better than the GPS's slow drift, because nothing else measures it. The filter tracks the vehicle's motion to centimetres (velocity to 3 cm/s), but its absolute position carries the receiver's 0.8 m drift, and its σ says so. Vertically, the barometer's 0.3 m drift sets the floor, and the GPS's 1.5 m vertical drift barely matters.

**In a hover**, the horizontal accelerometer bias and the tilt can't be separated: both look like a slightly tilted gravity vector. The tilt error is therefore 0.36° and the bias error 0.06 m/s², about three times the figure-8's. The covariance reports exactly that, and the NEES stays in band. Maneuvering is what makes them observable.

### Why the drifts are states
The usual shortcut treats GPS position error as white noise with its total variance, here √(0.2² + 0.8²) m horizontally. Repeated fixes then look independent, and averaging them looks as if it should beat the noise down. It can't, because the dominant error has a 60 s correlation time. The ablation (`--white-drifts`, same flights, same sensors):

| | Drifts in the state (19) | Drifts as white noise (15) |
|---|---|---|
| Horizontal position: actual / σ at 60 s | 0.81 / 0.78 m | 1.07 / **0.09 m** |
| Average NEES (expected 19 / 15) | 19.3 | **503** |
| Horizontal position RMSE | 0.84 m | 1.10 m |

The white-noise filter claims 9 cm while it is 1.1 m off: 12× overconfident. It's also less accurate, because it trusts each fix too much and follows the drift. CI gates the ablation too.

## Flying on the estimate
With `ClosedLoopConfig::estimate`, the controllers fly on the filter instead of the truth:
- position, velocity and attitude come from the EKF
- the rate loop gets the gyro less the estimated gyro bias
- the filter runs on the closed loop's own sensor models

It starts the way a real vehicle does:
- **Alignment.** Attitude comes from one accelerometer and one magnetometer sample (`qr_ekf_align`): tilt from gravity, and heading from the levelled field. Position and velocity come from the first GPS fix. Because that fix contains the GPS drift, the initial position error is exactly anti-correlated with the drift state's error, and the initial covariance says so (`P_pd = −σ_d²`). Without that cross term, the closed-loop NEES sat at the top of its band.
- **Pre-flight.** The filter runs for 5 s before the flight, with the vehicle held at its start: on the pad, or in straight, level flight for a moving start. A start that jumps from rest to 1.6 m/s would be no flight at all. The filter, rightly, gated out every GPS velocity that followed such a jump and never recovered; recovering from a lock-out like that is part of the failure handling still to come.
- **Home.** The converged estimate at the end of pre-flight is home, and the mission is flown relative to it, as an autopilot does. The GPS's drift at arming is common to home and to every later fix, so it cancels. What's left is how much the drift changes during the flight.

| Figure-8, 30 seeds × 60 s, RMS from 10 s | Horizontal | Vertical |
|---|---|---|
| Control: estimate vs reference | 9.5 cm | 2.6 cm |
| Navigation: truth vs estimate, relative to home | 0.51 m | 0.15 m |
| Navigation, absolute (with the drift at arming) | 1.05 m | 0.30 m |
| **Total: truth vs reference, from the launch point** | **0.51 m** | **0.15 m** |
| Baseline: the same flights on the true state | 6.5 cm | 0.1 cm |

![ekf flight](plots/ekf_flight.png)

**Reading the results:**
- **The controller loses little to the estimate.** It follows its estimate to 9.5 cm, against 6.5 cm on the truth.
- **The total error is the navigation error.** That's the GPS drift's change over the minute, which nothing on board can see.
- **The closed-loop NEES is 15.95** (band 13.1–17.0 for 30 seeds), so the filter stays consistent when its own output closes the loop.
- **The hover:** 0.50 m horizontal and 0.15 m vertical, with at most 2.7° of tilt.

## On the firmware
The same C filter runs on the STM32 ([estimator.c](../firmware/app/flight/estimator.c)) in the rate task. It runs right after each motor command, so control latency doesn't change.
- **Data sources:** IMU propagation uses each sample read over SPI. The barometer comes from the LPS25HB over I2C, using the ISA altitude against the standard 1013.25 hPa so that it is world z. The GPS fix and the magnetometer come through the HIL bridge, because this board has no part for them.
- **Arming:** it aligns and starts on the first frame with a fix and a field reading. At arming (the end of the pre-flight frames) it sets home and the controllers restart clean. The outer loops then fly on its estimate, and the rate loop uses its gyro bias.
- **Cost:** about 32,000 emulated cycles for a prediction, 30,000 for a GPS update, 12,000 for a magnetometer update and 5,400 for a barometer update. That's about 19% of the CPU at 1 kHz, and under 0.5 ms in the worst millisecond.
- **Optimizations:** sparse Φ products, sparse measurement rows, per-dt constants cached, a history ring stored against running correction sums (no shifting), and `-O2` for this one library. Together they cut the cost by 20–40%. The next step would be propagating the covariance every few IMU samples. The cycle counts come from Renode's instruction-level model; silicon with flash wait states will cost somewhat more.

In the HIL suite, the `hover_est` scenario has both the firmware and the in-process twin fly on their own EKF from the same sensor realizations. The firmware flies within 1.4 cm of the twin ([hil.md](hil.md)).

## Run it
```bash
cmake --build build --target qsim_ekf_drift qsim_ekf_run qr_ekf_tests qsim_tests
build/estimation/qr_ekf_tests                               # mechanization, Phi, covariance, updates
build/sim/qsim_tests --gtest_filter='EkfUpdates*'           # full-filter gate (20 runs, 30 s)
build/sim/qsim_tests --gtest_filter='EkfFlight*'            # flight on the estimate (8 seeds, 30 s)
build/sim/qsim_ekf_run --runs 100 --csv f8.csv              # the 100-run, 60 s study
build/sim/qsim_ekf_run --runs 100 --white-drifts --csv white.csv
python3 scripts/plot_ekf_run.py f8.csv white.csv docs/plots/ekf_run.png
build/sim/qsim_ekf_flight --seeds 30 --csv trace.csv       # flying on the estimate
python3 scripts/plot_ekf_flight.py trace.csv docs/plots/ekf_flight.png
scripts/run_hil.sh -- --scenario hover_est --check          # the firmware's own EKF, in the loop
build/sim/qsim_tests --gtest_filter='EkfPropagation*'       # Monte Carlo gate (40 runs, 10 s)
build/sim/qsim_ekf_drift --csv hover.csv                    # the 100-run, 30 s study
build/sim/qsim_ekf_drift --gyro-bias 0.0005 --csv low.csv   # the linear regime
build/sim/qsim_ekf_drift --trajectory figure8
python3 scripts/plot_ekf_drift.py hover.csv low.csv docs/plots/ekf_drift.png
```
