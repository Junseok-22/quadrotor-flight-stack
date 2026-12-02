# Architecture

Three programs fly together: the simulator on the host, the firmware on an emulated STM32F407, and the ground station. The flight code itself (controllers, EKF, trajectory evaluator, rotor-failure detector) is one heap-free, single-precision C library set. The simulator links the same source that the Cortex-M4 build cross-compiles, so every simulator result is a result for the firmware's code too.

## The system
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

- **Lockstep.** Every millisecond the simulator puts a SENSOR frame into the emulated UART while the emulation is paused, then advances Renode's virtual clock by exactly 1 ms. The firmware's reply drives the plant over the next step. Neither side can run ahead, however fast or slow the host is ([hil.md](hil.md#lockstep-step-by-step)).
- **The twin.** Beside the firmware, the simulator flies a second copy of the vehicle with the same C flight code compiled in-process, on the same physics, noise and wind. The gap between the two is the firmware's own contribution: scheduling, the real drivers, the link. It's gated in CI.
- **The ground station** sees only what a radio would carry: TELEM from the flight controller. From a simulation it also gets a TRUTH message, so the estimate can be judged ([ground_station.md](ground_station.md)).

## On the flight controller
```mermaid
flowchart TB
  UART["USART3<br/>RX interrupt · TX by DMA"] --> BR
  BR["bridge task, priority 7<br/>COBS/CRC decode<br/>SENSOR → wakes the rate task<br/>TRAJ → plan buffer"]
  BR -- "notify" --> RATE
  IMU["LSM6DSO over SPI"] --> RATE
  subgraph RATE["rate task, priority 6, 1 kHz (each SENSOR frame in the loop)"]
    direction TB
    R1["rate PID → mixer → MOTOR frame"]
    R2["EKF: IMU propagation<br/>GPS · baro · mag updates"]
    R3["rotor-failure detector"]
    R4["TELEM, every 20th step"]
  end
  ATT["attitude task, priority 5, 250 Hz<br/>quaternion P → rate setpoint"]
  POS["position task, priority 4, 50 Hz<br/>trajectory evaluation → cascaded PI<br/>→ attitude and thrust"]
  BARO["baro task, priority 3, 25 Hz<br/>LPS25HB over I2C"]
  CON["console, shell, timing report<br/>priority 1"]
  BR -. "plan, published by one index store" .-> POS
  R2 -- "estimate" --> POS
  POS -- "attitude setpoint" --> ATT
  ATT -- "rate setpoint" --> RATE
  BARO -- "altitude" --> R2
```

- **Static only.** Every task, queue and buffer is allocated statically; CI fails the build if anything references the heap, stdio or double-precision routines.
- **Single writer per resource.** The rate task is the bridge's only transmitter, so the transmit ring keeps one producer. Mailboxes between loops are one-deep queues overwritten by the writer.
- **Measured.** Each loop's jitter, release latency and execution time come from the DWT cycle counter. In the loop, the EKF's step and the rate loop's worst step go out in TELEM ([firmware.md](firmware.md)).

## Where each piece runs
| Code | Language | Simulator | Firmware | Ground |
|---|---|---|---|---|
| [`control/`](../control/): rate, attitude, position (cascaded and SE(3)), mixer, trajectory evaluator, rotor-failure detector | C11, float, no heap | ✓ | ✓ | |
| [`estimation/`](../estimation/): 19-state error-state EKF | C11, float, no heap | ✓ | ✓ | |
| [`firmware/lib/bridge`](../firmware/lib/bridge/): frames, COBS, CRC-16 | C11 | ✓ (link, telemetry) | ✓ | decoder in Python, pinned to a golden frame |
| [`sim/`](../sim/): plant, sensors, wind, scenarios, minimum-snap planner, HIL link | C++20, Eigen | ✓ | | |
| [`firmware/`](../firmware/): startup, clocks, drivers, DMA console, FreeRTOS loops | C11 | | ✓ | |
| [`matlab/`](../matlab/): linearization, loop design → `qr_ctrl_gains.h` | MATLAB | gains | gains | |
| [`ros2_ws/`](../ros2_ws/): `qr_ground` | Python, ROS 2 | | | ✓ |

## How it's checked
Every push runs four CI jobs:

| Job | What it runs |
|---|---|
| sim (release) | 208 host tests; the scenario Monte Carlo, 900 flights; the failure scenarios over 10 seeds; the ground station's decoder against the C golden frame |
| sim (ASan + UBSan) | the host tests under the sanitizers |
| firmware | the Cortex-M4 cross-compile; heap, stdio and double-precision checks; 21 Renode tests of boot, timing, drivers and console |
| hil | six flights of the firmware in the loop, each against its in-process twin: hover, 2 m step, gust, rotor failure, hover and an uploaded figure-8 on the firmware's own EKF |
