# Hardware in the loop: the simulator flies the firmware

The C++ simulator's physics and sensor models close the loop through the unmodified flight firmware, running on the emulated STM32F407 in Renode. The two programs exchange CRC-checked frames over the MCU's USART3, and they advance in lockstep, one millisecond at a time.

```mermaid
sequenceDiagram
    participant S as qsim_hil (simulator)
    participant R as Renode (virtual time)
    participant F as flight firmware (STM32F407)
    S->>R: SENSOR frame k over the USART3 socket (130 B, COBS + CRC-16)
    S->>R: run_for(1 ms) over external control
    R->>F: bytes arrive on USART3 at 2 Mbaud (450 µs)
    F->>F: RX interrupt → bridge task decodes → rate loop runs (24 µs)
    F->>R: MOTOR frame k over USART3 (31 B, 155 µs)
    R-->>S: run_for returns
    R->>S: MOTOR frame k from the socket
    S->>S: rotor commands → physics step k+1
```

## Why this way
- **The firmware is unmodified.** It's the same `flight.elf` the Renode tests boot, with its real drivers, FreeRTOS, mailboxes and C controllers. With the simulator attached, its drivers read sensors the simulator sets every step. Without it, the loops run exactly as before.
- **Lockstep, not real time.** The simulator advances Renode's virtual clock through Renode's external-control API: one step of physics, then exactly one step of emulated MCU time. The emulation never runs ahead of or behind the physics, however fast the host is. Today it runs at 0.4× real time.
- **The rate loop runs on data, as on a real flight controller.** On hardware the rate loop would be released by the IMU's data-ready interrupt. In the loop, each arriving SENSOR frame plays that role: the bridge task wakes the rate task, which computes and answers with a MOTOR frame for that sample. Each simulation step gets exactly one controller step, and nothing depends on the phase between the simulator's steps and the firmware's tick. The attitude, position and barometer loops stay on the tick.

## Sensors through the firmware's own drivers
Every step, before advancing the emulation, the simulator also sets the emulated sensors to that step's values:
- **IMU:** the LSM6DSO model's angular rate, acceleration and temperature
- **Barometer:** the LPS25HB model's pressure and temperature

It does this with one call to `feed()` ([hil_feed.py](../firmware/renode/hil_feed.py), loaded into Renode's monitor by `hil.resc`). The firmware then reads them as it would on the board:
- the rate loop reads the gyro over SPI with the LSM6DSO driver
- the barometer task reads pressure over I2C with the LPS25HB driver

The frame's copies stay in the frame, flagged `BRIDGE_SENSOR_PERIPH`, so the firmware can check its drivers against them. Pass `--frame-sensors` to skip feeding: the rate loop then takes the gyro from the frame.

**Why the monitor, and why one call.** Renode's external-control API advances time but can't set a model's properties, while its monitor can. A monitor command returns only once it has run, so the values are in place before `run_for` starts the step. That avoids the race UART bytes have. Each separate property set costs about 0.8 ms, so the nine values go in a single Python call.

**What the firmware sees** (2 m step, 2500 steps):

| Check | Result |
|---|---|
| Gyro read over SPI vs the simulator's value | max 4.04 dps, against a largest step-to-step change of 4.02 dps |
| Barometer altitude over I2C vs the true altitude change | max 4 mm |
| Flight vs the in-process controller | x within 3.8 cm (2.2 cm RMS); pitch within 4.5° |

The gyro reading is at most one IMU sample old. The model, like the chip, latches new values at its output data rate (1666 Hz), so a read can return the previous step's sample. It's also quantized to 70 mdps. That's the realistic sensor path, and the reason the flight differs from the in-process one slightly more than with the frame's floats. `run_hil.sh` gates both checks: gyro within one step's change plus one LSB, and altitude within 5 cm.

**Cost.** Feeding takes 7–9 ms of wall time per step, and `run_for` another 2.5–25 ms. That stepped call depends heavily on host thread scheduling: it varied tenfold between sessions on the same machine. A HIL flight with fed sensors runs at about 0.04–0.1× real time. Feeding is the obvious thing to speed up, for example by batching steps.

## Flight suite (CI)
[`scripts/hil_suite.sh`](../scripts/hil_suite.sh) flies six scenarios. Each runs in a fresh Renode, with the emulated sensors fed every step, alongside an **in-process twin**: the same C controller inside the simulator (`qsim::ClosedLoop`), with the same physics, sensor noise seed and wind. The firmware on the emulated MCU has to fly like its twin, and the CI `hil` job runs the suite on every push.

| Scenario | Flight | Gated on |
|---|---|---|
| `hover_noisy` | 4 s hover with the full sensor noise model (gyro and accelerometer noise and bias, barometer noise and drift) | error < 5 cm; within 5 cm of the twin; tilt < 5° |
| `step_2m` | a 2 m step in x, from rest | error < 5 cm after 2.5 s; final < 2 cm; within 8 cm of the twin; tilt < 40° |
| `gust` | hover through a 6 m/s, 1-cosine side gust (0.5 s rise, 1.5 s hold) | peak < 60 cm; final < 30 cm; within 8 cm of the twin; tilt < 30° |
| `rotor_fail` | the rear-right rotor dies 2 s into a noisy hover; the firmware's failure detector (in the rate task) must flag it in the `MOTOR` frames ([failures.md](failures.md)) | the right rotor, within 50 ms, never before; any flag in another scenario fails it |
| `figure8_est` | a **minimum-snap figure-8** planned by the simulator ([trajectory.md](trajectory.md)), uploaded to the firmware as TRAJ frames before the first step, and flown for one lap on the firmware's EKF, beside the twin flying the same plan | error from the launch-relative reference < 50 cm; within 10 cm of the twin; tilt < 25° |
| `hover_est` | **flying on the estimate:** the firmware's own EKF and the twin's, on the full sensor models, GPS and magnetometer in the frames; 2 s of pre-flight frames (vehicle held) let both filters converge, then 4 s of hover relative to home | error from the launch point < 30 cm; within 10 cm of the twin; tilt < 5° |

Every scenario must also be lossless on the link, and the firmware's drivers must read what was fed (see above).

| Scenario | Frames answered | Late | Max error | Twin's max error | Final error | Firmware vs twin | Max tilt |
|---|---|---|---|---|---|---|---|
| hover_noisy | 4000/4000 | 0 | 0.3 cm | 0.3 cm | 0.2 cm | **0.5 cm** | 0.5° |
| step_2m | 4000/4000 | 0 | 2.9 cm (after 2.5 s) | 2.4 cm | 0.3 cm | **3.9 cm** | 29.1° |
| gust | 5000/5000 | 0 | 47.9 cm | 47.9 cm | 20.4 cm | **0.5 cm** | 15.5° |
| rotor_fail | 2300/2300 | 0 | rear-right declared after **17 ms** | 17 ms | – | – | 33.5° (falling after the failure) |
| hover_est | 6000/6000 (incl. 2000 pre-flight) | 5 | 18.4 cm | 18.2 cm | 14.9 cm | **1.5 cm** | 2.8° |
| figure8_est | 10275/10275 (incl. 2000 pre-flight; the 8-segment plan uploaded) | 4 | 26.0 cm | 25.7 cm | 22.1 cm | **1.9 cm** | 15.4° |

From the CI run; no frame lost or damaged on either side. With frames injected through the monitor, the truth-fed scenarios have no late steps at all. Since the IMU's block data update is emulated (below), the firmware's gyro reads the fed value to 0.035 dps, and the truth-fed scenarios match their twins to 0.5 cm.

![hil flights](plots/hil_flights.png)

**What the results mean:**
- **The gust's 20 cm final error isn't a firmware problem.** The twin has it too: it's the velocity integrator's slow tail, found by the scenario suite ([scenarios.md](scenarios.md#known-limitations)). The twin comparison separates "the firmware is wrong" from "the controller design is limited".
- **Flying on the estimate, the firmware and its twin agree to 1.5 cm in a hover and 1.9 cm on the uploaded figure-8.** Both carry the same ~18 cm navigation error relative to home, from the GPS and barometer drifts' change, which neither can see. The firmware's own report (`ekf` line) agrees: navigation error at most 19 cm, attitude error at most 0.9°, and no measurement rejected except one barometer sample.
- **The noisy hover's early 7 mm dip is the gyro's turn-on bias** in the noise model, which the rate-loop integrator absorbs.
- **Where the small differences from the twin come from:**
  - the IMU's 70 mdps resolution and up-to-one-sample age through the real driver
  - single-precision arithmetic on the MCU
  - the loop phases inside each millisecond
  - the rare late step

## Protocol
[bridge_proto.h](../firmware/lib/bridge/bridge_proto.h) is portable C, compiled into both the firmware and the simulator.

**Framing.** A frame on the wire is `COBS(payload) 0x00`. COBS removes every zero byte from the payload, so `0x00` always marks a frame boundary, and a receiver resynchronizes at the next frame after any corruption.

**Payload.** `type (u8) | body | CRC-16/CCITT-FALSE (u16)`. Fields are little-endian, and floats are IEEE-754 binary32, encoded byte by byte so both ends agree. A frame whose length doesn't match its type is rejected.

| Message | Direction | Body | Frame |
|---|---|---|---|
| `SENSOR` | simulator → firmware | step number, simulated time, gyro, accelerometer, barometer pressure and temperature, true attitude, position and velocity, magnetometer, GPS fix (position, velocity, age), validity flags (including pre-flight) | 130 B |
| `MOTOR` | firmware → simulator | frame counter, the `SENSOR` step it answers, four rotor speed commands, flags | 31 B |

The true state stands in for the estimator, which comes later, just as in the in-process closed loop.

**Tests** ([test_bridge_proto.cpp](../firmware/lib/bridge/test/test_bridge_proto.cpp)):
- the CRC check value, and the published COBS vectors, including the 254-byte block edge cases
- bit-exact round trips, and the little-endian wire layout
- 500 frames split at random points
- recovery from line noise, a flipped bit, a truncated frame and a lost delimiter
- every single-bit error in a frame rejected
- 2 million random bytes, with none passing as a frame

## Lockstep, step by step
[RenodeLink](../sim/include/qsim/renode_link.hpp) runs one step as follows:
1. Put `SENSOR` k into the emulated USART3 through Renode's monitor (`rx()` in [hil_feed.py](../firmware/renode/hil_feed.py)), in the same command that sets the emulated sensors, while the emulation is paused. Any uplink frame (a trajectory segment) follows it in the same command. The firmware's replies come back over the USART3 socket.
2. `run_for(1 ms)` over external control. The bytes reach the emulated USART3 at 2 Mbaud. The firmware's receive interrupt wakes the bridge task at the delimiter, the rate loop runs, and `MOTOR` k goes out by DMA. That's about 0.65 ms of the millisecond.
3. Read the socket, waiting up to 5 ms of real time for bytes still crossing the host's TCP stack. Keep the `MOTOR` frame that answers k.
4. If none has arrived, give the emulation 50 µs slices until it does. Count the step as late.

The command for step k drives physics step k+1: the same one-step delay as the in-process closed loop.

**Why some steps are late, and why that's acceptable.** A few replies still cross the host's TCP stack after the step's real-time wait, and some steps are late for the firmware's own reasons (the switch from tick to frames at step 0). Frames used to be sent over the socket too, a different connection from `run_for`, so now and then one reached the emulated UART after the millisecond had already started. That injection race is gone: frames now go in through the monitor while the emulation is paused. Late steps never lose data:
- the step still waits for its reply
- the reply is still applied at the next step
- the counters report every late step

What they cost is a little virtual time, about 1 ms over 3 s. Even with them:
- **It isn't the firmware.** The firmware's own counters show the rate loop starting within 6 µs of each decode.
- **It isn't a slow host.** A 200 ms host wait or a 300 µs pause before `run_for` doesn't remove them.

Making steps bit-reproducible would need the data to enter through the same ordered connection that advances time, for example as an external-control bus peripheral the firmware reads. That's a different transport from a UART.

## Results (3000 steps, ideal sensors, hover at 10 m)

| | Value |
|---|---|
| `SENSOR` frames sent / `MOTOR` replies received | **3000 / 3000** |
| Missing, out-of-order, CRC or framing errors (simulator side) | **0** |
| CRC, framing, overflow errors and sequence gaps (firmware side) | **0** |
| Late replies | 1–4 per run (step 0, the switch from tick to frames, plus a few injection-race steps) |
| Virtual time beyond 3 s | 1–2 ms |
| Speed | 7.6 s wall per 3 s simulated: **0.39× real time** with sensors from the frames (on a good day: see Cost above); 0.04–0.1× with the emulated sensors fed |
| Firmware rate loop in the loop | 1000.00 µs period, 24 µs execution, 5.6 µs from decoded frame to loop start |
| Hover with the firmware's controllers closing the loop | max 9.1 mm, RMS 4.8 mm |

**Same flight, two ways.** A 2 m position step flown by the C controller inside the simulator (`qsim_track cascaded step`), and by the firmware in Renode (`qsim_hil --start-x -2`). The firmware's trajectory stays within 3.8 cm of the in-process one (1.4 cm RMS), with 0.0% vs 0.1% overshoot and 5 cm settling at 2.29 s vs 2.25 s. Most of the remaining difference is the virtual time added at late steps, plus single precision on the MCU. Regenerate the plot with [plot_hil_step.py](../scripts/plot_hil_step.py).

![hil vs sim](plots/hil_vs_sim_step.png)

[`scripts/run_hil.sh`](../scripts/run_hil.sh) also checks the firmware's view, from its console: frames received and sent, errors, gaps, and the longest frame time on the wire. The CI `hil` job runs 5000 steps with `--check`, and fails on any lost, damaged, unanswered or out-of-order frame on either side.

## What the emulator taught along the way
| Finding | Effect | Handling |
|---|---|---|
| Renode's STM32 UART model turns BRR into a baud rate assuming an 8 MHz peripheral clock, and paces bytes at that rate | The 2 Mbaud link ran at 382 kbaud: every reply arrived about 2.5 ms late. The console's 115200 baud really ran at 21917. | the board file gives USART2/3 their real 42 MHz clock ([quadrotor_f4_mcu.repl](../firmware/renode/quadrotor_f4_mcu.repl)) |
| The external-control server accepts a single connection | A port probe used to check that Renode was ready took that connection, and the simulator couldn't connect | the runner waits for Renode's "Listening" log line instead |
| Renode reads its monitor from stdin and exits at end-of-file | A headless background Renode quit immediately | the monitor goes on a TCP port (`-P`) |
| Bytes from the socket terminal can enter the UART after a `run_for` has begun, at host-thread timing | Late steps, and, once the firmware was busy estimating, received bytes lost: up to 1-4% of frames, varying with the host's load | frames go into the UART through the monitor while the emulation is paused: deterministic |
| A DMA burst to the UART's transmit register while a frame is being received costs a received byte (on silicon, transmit and receive are separate registers) | With telemetry sent after the 0.5 ms estimator step, its 140-byte burst could start inside the next SENSOR frame: a frame lost every few hundred, the same steps every run | the rate task transmits everything right after the command, in the quiet gap between frames (telemetry reports the previous step's estimate). Uplink frames (the trajectory) go before the first step, when the firmware isn't transmitting at all |
| The UART model doesn't raise ORE | The losses showed up as CRC errors, never as overruns | the firmware counts overruns anyway (silicon does raise ORE), and HIL requires zero; `qsim_hil` lists unanswered steps |
| The LSM6DSO model latches each new sample on its own 1666 Hz timer, and ignores BDU (block data update), so a sample can land between the low and high byte of one 16-bit output | Caught by the sensor cross-check in CI: one 17.4 dps gyro reading in a noisy hover, exactly 256 LSB off. A near-zero noisy gyro crosses a high-byte boundary all the time. | the board file emulates BDU: reading `OUT_TEMP_L`, where the driver's burst starts, snapshots the output block, and the rest of the burst reads the snapshot. Gyro vs frame is now below one step. |

## Run it
```bash
cmake --build build/fw && cmake --build build/rel --target qsim_hil
scripts/run_hil.sh -- --steps 3000 --check --log hover.csv
```
`qsim_hil` also takes:
- `--noisy`: the full sensor noise model
- `--frame-sensors`: don't feed the emulated sensors; the firmware takes the frames' values
- `--monitor-port`: Renode's monitor port (3458 in `run_hil.sh`)
- `--control-port` / `--uart-port`: other ports (match them in `hil.resc`)
- `--step-ms`: more virtual time per step, for measuring latency
- `--host-wait-ms`: how long to wait for bytes in transit
- `--start-x`: start this far from the firmware's hold point, for a step response

For an interactive session:
```bash
renode -e 'include @firmware/renode/hil.resc'
```
Then run `build/rel/sim/qsim_hil` in another terminal. The firmware's console shows the link and loop statistics live.
