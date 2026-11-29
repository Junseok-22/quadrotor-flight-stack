# Quadrotor Flight Stack

[![ci](https://github.com/Junseok-22/quadrotor-flight-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/Junseok-22/quadrotor-flight-stack/actions/workflows/ci.yml)

Simulator, controllers, EKF, and STM32F4 firmware (Renode HIL), with a ROS 2 ground station.

| Dir | Contents |
|---|---|
| `sim/` | C++20 rigid-body sim (Eigen, GTest) |
| `control/` | Flight controllers in plain C |
| `estimation/` | Error-state EKF |
| `firmware/` | STM32F4 firmware (arm-none-eabi, FreeRTOS, Renode) |
| `ros2_ws/` | ROS 2 ground station (Lyrical on Ubuntu 26.04) |
| `matlab/` | Modeling, linearization, and control design |
| `docs/` | Write-ups and plots |
| `scripts/` | Environment setup and checks |

## Setup (WSL2 Ubuntu 26.04)
```bash
bash scripts/setup_wsl.sh   # one-time, needs sudo
bash scripts/check_env.sh   # builds and runs a hello-world in each toolchain
```

## Build and test
```bash
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```
Frame and quaternion conventions are in [docs/conventions.md](docs/conventions.md). The attitude controller design (MATLAB) is in [docs/control_design.md](docs/control_design.md).
On Windows, install MATLAB (Control System Toolbox and Simulink) and the Foxglove desktop app, then run `matlab/hello_day0.m`.

## Running the sim
```bash
build/sim/qsim_run hover|spinup|wind log.csv 5
python3 scripts/plot_log.py log.csv log.png

build/sim/qsim_sensors logs/ 8          # open-loop maneuver with all sensors
build/sim/qsim_track cascaded figure8 log.csv   # or geometric / geometric_noff; hover|step|figure8|figure8_fast
python3 scripts/plot_sensors.py logs/ sensors.png
```

![sensors](docs/plots/sensors.png)

The C flight controller ([control/](control/)) flying the nonlinear sim, compared with the MATLAB design:

![closed loop](docs/plots/step_compare.png)

Position tracking with the cascaded PID and the geometric SE(3) controller (see [docs/control_design.md](docs/control_design.md#position-control-cascaded-pid-vs-geometric-se3)):

![tracking](docs/plots/tracking_compare.png)
