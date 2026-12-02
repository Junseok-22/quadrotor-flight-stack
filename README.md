# Quadrotor Flight Stack

[![ci](https://github.com/Junseok-22/quadrotor-flight-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/Junseok-22/quadrotor-flight-stack/actions/workflows/ci.yml)

A quadrotor flight stack built from scratch. It has:
- a nonlinear simulator in C++
- flight controllers in plain C, designed in MATLAB
- scenario tests that gate CI
- bare-metal STM32F407 firmware, tested on an emulated board in Renode
- hardware in the loop: the simulator flies that firmware, in lockstep, over a UART link

The controllers and the estimator are heap-free, single-precision C. The same source runs in the simulator and cross-compiles for a Cortex-M4.

![demo](docs/media/demo.gif)

*Rendered from logged runs ([`make_demo.py`](scripts/make_demo.py)): the firmware in the loop flying an uploaded figure-8 on its own EKF, a 10 s GPS outage, and a dead rotor being named. Also as a 24 fps video: [demo.mp4](docs/media/demo.mp4).*

## Results at a glance
| | Result | Checked by |
|---|---|---|
| **Attitude control** | The C controller reproduces the MATLAB design to **0.06° RMS**. Rate loop PM 69° / GM 20 dB, attitude loop PM 64° / GM 13 dB, with motor lag and loop delay in the model | unit test against the MATLAB response |
| **Trajectory tracking** | Minimum-snap figure-8 to **5.9 cm RMS**; 9.3 cm flown on the EKF's estimate. Cascaded PID 6.1 cm vs geometric SE(3) 11.3 cm on the analytic figure-8 | unit tests |
| **Robustness** | **900 flights per push**: 9 scenarios × 2 controllers × 50 seeds of Dryden turbulence, a 10 m/s gust, 10 m waypoint hops, +40% payload, a launch thrown at 120° tilt | CI Monte Carlo |
| **Real-time firmware** | 1 kHz rate loop over 60,000 iterations: **1.25 µs max jitter**, 2.8 µs max release latency, no misses. The EKF in the rate task takes about 19% of the CPU | Renode tests |
| **Hardware in the loop** | **10,275 / 10,275 frames**, lossless. On an uploaded figure-8, flying its own EKF, the firmware stays within **1.9 cm** of its in-process twin | CI, every push |
| **Estimation** | 19-state ES-EKF: average NEES **19.3** against an expected 19; velocity 3.2 cm/s, tilt 0.11°, gyro bias 0.018 °/s | 100-run Monte Carlo |
| **Failures** | Dead rotor named in **15–17 ms** (17 ms on the firmware), with **no false alarm in 900 flights**. 10 s GPS outages flown within 1.6σ of the filter's prediction; a lock-out at 17σ recovered in 0.5 s | CI, 10 seeds each |
| **Footprint** | Flight firmware 55.3 KB of flash, 51.4 KB of RAM. The flight code is 13.3 KB: controllers, trajectory evaluator and rotor-failure detector 7.5 KB, EKF 5.8 KB, no static RAM in the controllers. No heap, no stdio, no double precision | CI symbol checks |
| **Tests** | 208 host tests (also under ASan + UBSan), 21 Renode tests, 6 HIL flights | 4 CI jobs |

## Highlights
- **Model-based control design.** The rate and attitude loops are tuned in MATLAB on a linearized model that includes:
  - motor lag
  - the gyro filter
  - a 1.5-sample loop delay

  Margins: rate loop PM 69° / GM 20 dB, attitude loop PM 64° / GM 13 dB. In the nonlinear sim, the C implementation reproduces the MATLAB step response to **0.06° RMS**.
- **Two position controllers, compared fairly.** A cascaded PID and a geometric SE(3) controller (Lee et al., 2010) with differential-flatness feed-forward. Their translational laws are made provably identical, so the comparison isolates the attitude layer. The cascaded controller tracks a figure-8 to **6.1 cm RMS**, against 11.3 cm for the geometric one. With 30 ms of motor lag, a PD law on SO(3) gets about 2.5× less attitude bandwidth than a rate loop with derivative feedback.
- **Scenario tests gated in CI.** Each CI run makes 900 flights: 9 scenarios × 2 controllers × 50 seeds. The scenarios cover:
  - Dryden turbulence and 1-cosine gusts
  - aggressive waypoint hops
  - an unmodelled +40% payload
  - a thrown, tumbling launch

  The suite found four controller problems on its first run: integrator authority, tilt overshoot on heading changes, bent paths from per-axis velocity clamping, and the mixer at zero thrust. All four are fixed, and three now have regression gates.
- **Embedded-ready C.** The controllers, trajectory evaluator and rotor-failure detector are 7.5 KB of code at `-Os`, with 0 B of static RAM; the EKF is 5.8 KB. CI fails if the Cortex-M4 build references the heap, stdio, or any double-precision routine.
- **Bare-metal firmware with no vendor HAL.** The register map, startup code, 168 MHz clock tree, drivers and fault reporter are all written here. The heap-free printf formats `%f` with integer arithmetic only, and matches glibc byte-for-byte on 200,000 random doubles.
- **Flight loops on FreeRTOS.** Rate, attitude and position loops run at 1 kHz, 250 Hz and 50 Hz, with static allocation only. Cycle-counter instrumentation reports per-loop jitter, release latency and execution time. In Renode the rate loop runs 60,000 iterations with **1.25 µs max jitter, 2.8 µs max release latency and no misses**. A deliberately injected 50 µs critical section shows up in the report as the expected ~30 µs, which checks the instrument itself. CI boots both firmware images in Renode and asserts on all of it.
- **My own sensor drivers: an LSM6DSO IMU over SPI and an LPS25HB barometer over I2C.** Each identifies its part, resets it, configures it, and verifies the configuration by reading it back. Both are unit-tested against fake devices and verified in Renode by injecting values into the sensor models: rates and accelerations read back within 1 LSB, pressure within 0.01 hPa, and altitude matches the ISA model. A missing sensor is reported without stopping the loops. The read-back checks found a gap in each of Renode's sensor models, which I patched in the board description rather than weakening the drivers.
- **A buffered console and command shell.** Transmit goes through DMA from a lock-free ring, so no task waits for the UART and lines never interleave: 150 kB flooded through a 2 kB ring arrives complete. Receive is interrupt-driven, feeding a shell with `stats`, `sensors`, `reset` and more.
- **Hardware in the loop, in lockstep.** The C++ simulator flies the unmodified firmware on the emulated MCU. Sensor and motor frames (COBS + CRC-16, a protocol shared by both ends) cross USART3, while the simulator advances Renode's virtual clock one millisecond per step. In the loop, the rate loop runs on each sensor frame, as a real flight controller runs on its gyro's data-ready interrupt. Each step the simulator also sets the emulated IMU and barometer, so the firmware's own SPI and I2C drivers read the simulated data. Its gyro reading is at most one sample old, and its barometer altitude is within 4 mm of the truth. Results: **every frame answered with no loss or corruption on either side** in all six CI flights (up to 10,275 frames), and the firmware flies within 0.5–3.9 cm of its in-process twin. CI runs it on every push.
- **An error-state EKF that is consistent, not just accurate.** It's a 19-state ES-EKF in plain C, single precision, so the simulator runs exactly what the STM32 will. It fuses the IMU, GPS (with its 100 ms latency), barometer and magnetometer, using sequential scalar updates (no matrix inverse) and a 5σ gate.
  - **Accuracy,** over 100 sensor realizations on a figure-8: velocity to **3.2 cm/s**, tilt to **0.11°**, heading to 0.18°, and the gyro bias estimated to 0.018 °/s from a 0.5 °/s turn-on spread.
  - **Consistency:** average NEES 19.3 against an expected 19, inside its 95% band 97% of the time. That needs the GPS's and barometer's slow drifts in the state. Treated as white noise, the usual shortcut, the filter claims 9 cm while it is 1.1 m off (NEES 503).
  - **Prediction alone was checked first:** the transition matrix matches the nonlinear propagation to 0.2%, and IMU-only drift matches a closed-form budget (12.1 m after 10 s, 91% of the variance from the gyro bias).

  Derivation in [docs/ekf.md](docs/ekf.md).
- **Minimum-snap trajectories, planned on the ground and flown by the firmware.** Waypoints become 7th-order polynomial segments minimizing snap, solved exactly as a KKT system. Speed and acceleration limits come from one exact time-scaling factor: in normalized time, the optimal coefficients don't change. The plan is uploaded over the bridge, and the firmware's position loop flies it from home with velocity and acceleration feed-forward. A figure-8 through 8 waypoints is tracked to **5.9 cm RMS** (6.4 cm on the analytic lemniscate), and to 9.3 cm on the EKF's estimate.
- **Failures, detected and flown through.**
  - **Rotor failures:** a dead rotor is named in **15–17 ms** by a torque-residual detector in plain C, in the simulator and on the firmware in the loop. Partial failures take 23–31 ms.
  - **No false alarms:** none in 900 Monte Carlo flights, through turbulence, gusts, aggressive missions, payload and a tumbling launch, with a 4.5× margin under the threshold.
  - **GPS outages:** 10 s outages are flown through on dead reckoning that stays within 1.6σ of its own prediction.
  - **Lock-out:** when an accelerometer fault makes the filter confidently wrong (17σ), it recovers in 0.5 s with a reset instead of locking out.
- **A ROS 2 ground station.** The firmware sends 50 Hz telemetry over its link, as a flight controller does over a radio. The ROS 2 package turns it into standard topics:
  - odometry carrying the filter's covariance
  - truth for comparison (from a simulation)
  - a 3σ uncertainty ellipsoid
  - diagnostics

  It also provides a Foxglove layout and MCAP recording. The Python decoder is pinned to the C encoder by a shared golden frame, which CI checks.
- **Testing the emulator too.** A 60 s timing run caught rate-loop latency jumping to 147 µs. Experiments isolated it to how Renode's I2C model synchronises with the CPU, not the firmware. A finer quantum fixed it, and every emulator gap found so far is documented with its workaround.
- **CI.** Release and ASan/UBSan builds with 208 host tests, an ARM cross-compile with 21 Renode tests, a hardware-in-the-loop run, and a scenario Monte Carlo whose results table is posted to the job summary.

## Architecture
```mermaid
flowchart LR
  subgraph HOST["Host: C++20 simulator"]
    direction TB
    PLAN["Minimum-snap planner<br/>KKT solve, time scaling"]
    PLANT["Plant: rigid body, 4 rotors<br/>motor lag, drag, wind, rotor failures<br/>RK4, 1 kHz"]
    SENS["Sensor models<br/>IMU · baro · mag · GPS<br/>noise, bias walk, latency, outages"]
    TWIN["In-process twin<br/>the same C flight code"]
    PLANT --> SENS
  end
  subgraph MCU["Renode: emulated STM32F407, FreeRTOS"]
    direction TB
    DRV["SPI IMU and I2C barometer drivers"]
    FW["Flight loops<br/>rate · attitude · position<br/>EKF · rotor-failure detector"]
    DRV --> FW
  end
  GS["ROS 2 ground station<br/>topics · Foxglove · MCAP"]
  SENS -- "SENSOR frames, 1 kHz<br/>(COBS + CRC-16 over USART3)" --> FW
  SENS -. "values set in the emulated<br/>IMU and barometer every step" .-> DRV
  PLAN -- "TRAJ segments<br/>(uplink, pre-flight)" --> FW
  FW -- "MOTOR frames, 1 kHz<br/>rotor commands, failure flag" --> PLANT
  FW -- "TELEM, 50 Hz<br/>estimate, σ, biases, timing" --> GS
  SENS -. "same sensor data" .-> TWIN
```

The simulator flies the unmodified firmware in lockstep, one millisecond at a time, beside an in-process twin running the same C flight code. The firmware's tasks, the lockstep and where each piece runs: [docs/architecture.md](docs/architecture.md).

## Results
### Attitude: C controller vs the MATLAB design
A 10° roll step, flown by the C controller in the nonlinear sim and overlaid on the MATLAB linear response:

![closed loop](docs/plots/step_compare.png)

### Position tracking
| Controller | Figure-8 RMS (8 s lap) | Fast figure-8 RMS (~40° tilt) | 2 m step |
|---|---|---|---|
| Cascaded PID | **6.1 cm** | **15.9 cm** | 0.1% overshoot, 2.25 s |
| Geometric SE(3) | 11.3 cm | 17.3 cm | 0.5% overshoot, 3.15 s |
| Geometric, no rate feed-forward | 12.2 cm | 87.1 cm | — |

![tracking](docs/plots/tracking_compare.png)

### Scenario suite (50 seeds each, worst case)
| Scenario | Cascaded | Geometric |
|---|---|---|
| Hover, moderate Dryden turbulence | 37 cm RMS | 39 cm RMS |
| Steady 14 m/s wind | 0.1 cm steady-state error | 0.1 cm |
| 10 m/s 1-cosine gust | 92 cm peak deviation | 105 cm |
| Waypoint box: 10 m hops, 90° yaw steps | 13.8 s, no overshoot | 16.6 s, no overshoot |
| +40% unmodelled payload, figure-8 | 24 cm RMS | 32 cm RMS |
| Thrown at 120° tilt, 8 rad/s | upright in 1.6 s, 0.7 m altitude lost | 3.5 s, 3.3 m |

![scenarios](docs/plots/scenarios.png)

### Hardware in the loop: my own firmware flying
The firmware on the emulated STM32 flies the simulator's vehicle through its real SPI and I2C drivers, in lockstep over the bridge, against an in-process twin: the same C code inside the simulator, with the same physics, noise and wind. All six flights are gated in CI on every push ([docs/hil.md](docs/hil.md)).

| Scenario | Frames answered | Max error | Firmware vs in-process twin |
|---|---|---|---|
| Hover, full sensor noise | 4000/4000 | 0.3 cm | 0.5 cm |
| 2 m position step | 4000/4000 | 2.9 cm after 2.5 s | 3.9 cm |
| 6 m/s side gust | 5000/5000 | 47.9 cm (twin: 47.9 cm) | 0.5 cm |
| Rear-right rotor dies in a noisy hover | 2300/2300 | declared after **17 ms** (twin: 17 ms) | – |
| Hover on the firmware's own EKF | 6000/6000 | 18.4 cm from the launch point (twin: 18.2 cm) | 1.5 cm |
| Uploaded minimum-snap figure-8 on the firmware's own EKF | 10275/10275 | 26.0 cm (twin: 25.7 cm) | **1.9 cm** |

![hil flights](docs/plots/hil_flights.png)

### Fully estimated flight
The cascaded controller flies a 60 s figure-8 on the EKF's estimate alone, over 30 seeds. Alignment comes from the accelerometer and magnetometer, the filter converges for 5 s before the flight, and the mission is flown relative to home.

| RMS from 10 s | Horizontal | Vertical |
|---|---|---|
| Control: the estimate vs the reference | 9.5 cm (6.5 cm flying on truth) | 2.6 cm |
| Total: the truth vs the reference, from the launch point | 0.51 m | 0.15 m |

The total is the GPS drift's change over the minute, which nothing on board can see. The closed-loop NEES stays inside its band.

On the firmware the same filter runs in the 1 kHz rate task, at about 19% of the CPU. In the loop, the firmware's own EKF flies within 1.5 cm of the in-process twin (1.9 cm on an uploaded minimum-snap figure-8).

![ekf flight](docs/plots/ekf_flight.png)

### Minimum-snap figure-8
Eight waypoints, a periodic plan limited to 1.6 m/s and 2.5 m/s² per axis (the speed limit binds), flown by the cascaded controller ([docs/trajectory.md](docs/trajectory.md)):

![min snap](docs/plots/min_snap.png)

### Failures
Rotor-failure detection, and the EKF through a GPS outage and through a lock-out ([docs/failures.md](docs/failures.md)):

![failures](docs/plots/failures.png)

### Ground station
The flight controller's telemetry as ROS 2 topics, recorded to MCAP and rendered with the panels of the Foxglove layout ([docs/ground_station.md](docs/ground_station.md)):

![ground station](docs/plots/ground_station.png)

### Error-state EKF: accurate, and honest about it
IMU, GPS, barometer and magnetometer: 100 independent realizations of every sensor model, each driving its own filter, on a 60 s figure-8.

| RMSE, 10–60 s | EKF | Raw sensor | Filter's σ matches? (average NEES, expected 19) |
|---|---|---|---|
| Horizontal / vertical position | 0.84 / 0.29 m | GPS 1.22 / 1.56 m, barometer 0.32 m | **19.3**, in its 95% band 97% of the time |
| Velocity | 3.2 cm/s | – | |
| Tilt / heading | 0.11° / 0.18° | – | |
| Gyro bias | 0.018 °/s (turn-on spread 0.5 °/s) | – | |

Absolute position can't beat the GPS's own 0.8 m drift, which nothing else measures, and the filter's σ says exactly that. With that drift treated as white noise instead, the filter claims 9 cm while it is 1.1 m off.

![ekf run](docs/plots/ekf_run.png)

Before the updates, the prediction alone. With no measurement updates, IMU dead reckoning drifts exactly as the covariance and a closed-form budget predict. The NEES shows where the linearization stops holding.

| Hover, prediction only | 1 s | 5 s | 10 s |
|---|---|---|---|
| Horizontal position: actual RMS / filter σ / closed form | 4.5 / 4.3 / 4.3 cm | 1.79 / 1.71 / 1.71 m | 12.6 / 12.1 / 12.1 m |
| Tilt: actual / σ | 0.42 / 0.41° | 2.06 / 2.03° | 4.11 / 4.05° |

![ekf drift](docs/plots/ekf_drift.png)

## Status
| Area | |
|---|---|
| Simulator: rigid body, rotors, drag, wind, sensor models | ✅ |
| Control design in MATLAB; rate/attitude controllers in C | ✅ |
| Position control: cascaded PID and geometric SE(3) | ✅ |
| Scenario tests and Monte Carlo in CI | ✅ |
| STM32F407 bring-up: startup, clocks, console, fault reporting, Renode tests in CI | ✅ |
| FreeRTOS flight loops with jitter / latency instrumentation | ✅ |
| IMU: SPI driver for the LSM6DSO, read by the 1 kHz rate loop | ✅ |
| Barometer: I2C driver for the LPS25HB; buffered DMA console with a command shell | ✅ |
| Hardware-in-the-loop bridge: lockstep simulator ↔ firmware over USART3, lossless | ✅ |
| Simulated sensor data into the emulated IMU and barometer, read by the real drivers | ✅ |
| Closed-loop flight on the firmware gated in CI: noisy hover, 2 m step, gust, each against an in-process twin | ✅ |
| Error-state EKF: derivation, IMU propagation in C, drift and NEES checks against the sensor model in CI | ✅ |
| EKF updates (GPS with latency, barometer, magnetometer), bias and drift estimation; RMSE and NEES gated in CI | ✅ |
| Flight on the estimated state, in the simulator and on the firmware (EKF in the rate task), gated in CI | ✅ |
| ROS 2 ground station: telemetry from the firmware (or the sim) to topics, Foxglove layout, MCAP recording | ✅ |
| Minimum-snap trajectories through waypoints, uplinked to the firmware and flown on the estimate | ✅ |
| Failures gated in CI: rotor-failure detection (sim and firmware), GPS outage and lock-out recovery, gust on the estimate | ✅ |
| Demo, architecture, results | ✅ |

## Repository layout
| Dir | Contents |
|---|---|
| [`sim/`](sim/) | C++20 simulator: rigid body, rotors, sensors, wind, closed loop, scenarios (Eigen, GTest) |
| [`control/`](control/) | Flight controllers in plain C11: rate/attitude, cascaded position, geometric SE(3), mixer |
| [`matlab/`](matlab/) | Equations of motion, linearization, loop design; generates `qr_ctrl_gains.h` |
| [`firmware/`](firmware/) | STM32F407 firmware: BSP, FreeRTOS flight loops, IMU and barometer drivers, DMA console and shell, heap-free printf; Renode board and tests |
| [`estimation/`](estimation/) | Error-state EKF in plain C11: IMU propagation, GPS / barometer / magnetometer updates |
| [`ros2_ws/`](ros2_ws/) | ROS 2 Lyrical ground station (`qr_ground`): telemetry to topics, Foxglove layout, recording |
| [`docs/`](docs/) | Design write-ups and plots |
| [`scripts/`](scripts/) | Environment setup, plotting, embedded checks |

## Build and run
Developed on WSL2 Ubuntu 26.04. CI runs on Ubuntu 24.04.
```bash
git clone --recurse-submodules https://github.com/Junseok-22/quadrotor-flight-stack.git   # FreeRTOS kernel
bash scripts/setup_wsl.sh            # one-time: compilers, Eigen, GTest, ARM toolchain, Renode, ROS 2
bash scripts/check_env.sh            # builds a hello-world in each toolchain

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build -j            # 208 tests
```

Run the simulator and controllers:
```bash
build/sim/qsim_track cascaded figure8 log.csv           # or geometric | geometric_noff; hover | step | figure8_fast
build/sim/qsim_scenarios --seeds 50                     # scenario Monte Carlo, markdown table
build/sim/qsim_scenarios --log-dir logs/ && python3 scripts/plot_scenarios.py logs/ scenarios.png
build/sim/qsim_sensors logs/ 8 && python3 scripts/plot_sensors.py logs/ sensors.png
build/sim/qsim_ekf_drift --csv hover.csv                # EKF prediction-only Monte Carlo (100 runs, 30 s)
build/sim/qsim_ekf_run --runs 100                       # full EKF Monte Carlo: RMSE and NEES (--white-drifts: the ablation)
build/sim/qsim_ekf_flight --seeds 30                    # flying on the estimate: control / navigation / total error
build/sim/qsim_min_snap --csv trace.csv                 # minimum-snap figure-8: plan, limits, tracking
build/sim/qsim_failures --seeds 10                      # rotor failures, GPS outage / lock-out, gust on the estimate
python3 scripts/make_demo.py build/hil/figure8_est.csv logs/ demo.gif --fps 24 --mp4 demo.mp4   # the demo, from a HIL log and qsim_failures --log-dir logs/
```

Build the firmware, check it, and run it on the emulated board:
```bash
cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
cmake --build build/fw
scripts/check_embedded.sh build/fw/control/libqr_ctrl.a build/fw/estimation/libqr_ekf.a build/fw/lib/fmt/libqr_fmt.a
scripts/check_embedded.sh --allow-float-promotion build/fw/app/blinky/blinky.elf build/fw/app/flight/flight.elf
renode -e '$elf=@build/fw/app/flight/flight.elf; include @firmware/renode/quadrotor.resc; start'
renode-test firmware/renode/tests/*.robot
```

Fly the firmware from the simulator (hardware in the loop, in Renode):
```bash
cmake --build build --target qsim_hil
scripts/run_hil.sh --build build -- --scenario step_2m --check   # one flight
scripts/hil_suite.sh --build build                                 # all six, with a results table
```

Ground station (ROS 2; [docs/ground_station.md](docs/ground_station.md)):
```bash
(cd ros2_ws && colcon build --packages-select qr_ground) && source ros2_ws/install/setup.bash
ros2 launch qr_ground ground_station.launch.py          # telemetry node + foxglove_bridge (ws://localhost:8765)
build/sim/qsim_telemetry --duration 120                 # live source: the estimated figure-8, real time
scripts/record_flight.sh build/bags/f8 --sim --duration 60 && python3 scripts/plot_bag_dashboard.py build/bags/f8 dash.png
```

The control design needs MATLAB with the Control System and Symbolic Math toolboxes. `matlab/design_attitude.m` regenerates the gains, margins and reference responses.

## Documentation
- [Architecture](docs/architecture.md): the three programs, the firmware's tasks, where each piece of code runs, what CI checks
- [Conventions](docs/conventions.md): frames (ENU / FLU), quaternions, rotor order
- [Control design](docs/control_design.md): model, loop shaping, C implementation, cascaded vs geometric comparison
- [Failures](docs/failures.md): rotor-failure detection and isolation, GPS outages, lock-out recovery, gusts
- [Minimum-snap trajectories](docs/trajectory.md): the QP, time scaling for limits, the uplink, the figure-8
- [Ground station](docs/ground_station.md): telemetry messages, ROS 2 topics, Foxglove, recording
- [Error-state EKF](docs/ekf.md): derivation, discretization, expected drift, measurement models, GPS latency, accuracy and consistency
- [Scenario tests](docs/scenarios.md): wind model, scenarios, Monte Carlo results, what they caught
- [Hardware in the loop](docs/hil.md): lockstep bridge between the simulator and the firmware in Renode, protocol, results
- [Firmware](docs/firmware.md): boot, clock tree, heap-free printf, fault reporting, FreeRTOS loops and their timing, the IMU and barometer drivers, the console and shell, the emulated board and where it differs from silicon
