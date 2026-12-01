# Firmware

Bare-metal firmware for an STM32F407 (Cortex-M4F, 168 MHz) on the STM32F4 Discovery pinout. There's no vendor HAL: the register map, startup code and drivers are in this repository. The firmware runs in [Renode](https://renode.io) on an emulated board, and CI tests it there.

Current state:
- **Done:**
  - board bring-up: clock tree, time base, console with a heap-free printf, fault reporting
  - FreeRTOS running the rate, attitude and position loops at 1 kHz, 250 Hz and 50 Hz, with timing instrumentation
  - the LSM6DSO IMU over SPI: my own driver, with the rate loop reading its gyro every millisecond
  - the LPS25HB barometer over I2C, read at 25 Hz, with altitude from the ISA model
  - a buffered console (DMA transmit, interrupt receive) with a command shell
  - a hardware-in-the-loop bridge: the simulator flies this firmware in lockstep over USART3, setting the emulated IMU and barometer every step so the real SPI and I2C drivers read simulated data ([hil.md](hil.md))
  - the error-state EKF ([estimator.c](../firmware/app/flight/estimator.c), [ekf.md](ekf.md#on-the-firmware)), running in the rate task after each motor command, with the outer loops flying on its estimate in the loop (GPS and magnetometer through the bridge)
- **Without a simulator,** the attitude and position loops run on a synthetic hovering state; with a simulator that sends no GPS, they run on its true state.

## Layout
| Dir | Contents |
|---|---|
| [`bsp/stm32f407/`](../firmware/bsp/stm32f407/) | Register map, startup and vector table, clock tree, GPIO, UART and buffered serial (DMA), SPI, I2C, SysTick and DWT time base, board pinout, linker script |
| [`sys/`](../firmware/sys/) | Console (`console_printf`, `console_read`) and the fault reporter |
| [`lib/ringbuf/`](../firmware/lib/ringbuf/) | Lock-free single-producer/single-consumer byte ring. Also unit-tested on the host. |
| [`lib/bridge/`](../firmware/lib/bridge/) | Simulator bridge protocol (COBS + CRC-16 frames), shared with the simulator and unit-tested on the host |
| [`lib/fmt/`](../firmware/lib/fmt/) | `qr_fmt`, the heap-free printf. Also built and unit-tested on the host. |
| [`rtos/`](../firmware/rtos/) | `FreeRTOSConfig.h` and the kernel hooks |
| [`lib/loopstats/`](../firmware/lib/loopstats/) | Loop timing statistics (jitter, latency, execution time). Also unit-tested on the host. |
| [`app/blinky/`](../firmware/app/blinky/) | Bring-up app: boot banner, heartbeat LED, timing check, fault demo |
| [`app/flight/`](../firmware/app/flight/) | Flight firmware: the control loops and the barometer loop as FreeRTOS tasks, the estimator, telemetry, the command shell, and the simulator bridge |
| [`drivers/lsm6dso/`](../firmware/drivers/lsm6dso/) | LSM6DSO IMU driver. Portable, and unit-tested on the host against a fake device. |
| [`drivers/lps25hb/`](../firmware/drivers/lps25hb/) | LPS25HB barometer driver. Portable, and unit-tested on the host against a fake device. |
| [`third_party/FreeRTOS-Kernel/`](https://github.com/FreeRTOS/FreeRTOS-Kernel) | FreeRTOS V11.3.3, MIT license (git submodule) |
| [`renode/`](../firmware/renode/) | Board description, interactive script, and Robot Framework tests |
| [`../control/`](../control/) | The flight controllers, cross-compiled from the same sources the simulator runs |
| [`../estimation/`](../estimation/) | The error-state EKF, likewise (built at `-O2`: it runs at 1 kHz) |

## Boot
`Reset_Handler` in [startup.c](../firmware/bsp/stm32f407/startup.c) does the following in order:
1. Enables the FPU (CPACR), before any floating-point instruction can run.
2. Copies `.data` from flash and zeroes `.bss`.
3. Points `VTOR` at the vector table, which has all 16 + 82 entries from RM0090 table 61.
4. Brings up the clock tree.
5. Runs constructors, then calls `main`.

Every interrupt handler is a weak alias. An interrupt with no handler installed ends up in the fault reporter, so it doesn't spin silently.

**Clock tree.** The 8 MHz HSE crystal drives the PLL (M 8, N 336, P 2, Q 7):

| Clock | Frequency |
|---|---|
| SYSCLK / HCLK | 168 MHz |
| APB1 | 42 MHz |
| APB2 | 84 MHz |
| USB / SDIO | 48 MHz |

Before switching, the firmware sets 5 flash wait states and voltage scale 1. Each step has a timeout. If the crystal or PLL doesn't start, the board stays on the 16 MHz HSI, and the boot banner says so.

**Memory.**

| Region | Used for | Size used |
|---|---|---|
| Flash | code, constant data | 7.8 KB of 1 MB |
| SRAM | `.data`, `.bss`, `.noinit` (DMA-reachable) | 32 B of 128 KB |
| CCM | main stack (8 KB reserved; linking fails if it doesn't fit) | 8 KB of 64 KB |

CCM is zero-wait-state and DMA can't reach it, which suits a stack. The firmware is built `-Os -g` with `-Wall -Wextra -Wconversion -Wdouble-promotion -Werror`.

## Console and `qr_fmt`
`console_printf` formats with [qr_fmt](../firmware/lib/fmt/qr_fmt.h) and writes to USART2 (PA2/PA3, 115200 8N1) through the buffered serial driver (see [below](#console-dma-transmit-interrupt-receive-and-a-shell)). Newlib's printf was ruled out for three reasons:
- it allocates its stdio buffers with `malloc` on first use
- it isn't reentrant under an RTOS without extra hooks
- `%f` needs `-u _printf_float` and the double-precision soft-float library

**How `qr_fmt` works.** It has no state and uses no heap. It formats `%f` from the IEEE-754 bit pattern with integer arithmetic only:
1. The value splits into a 64-bit integer part and a binary fraction `frac/2^k`.
2. The `p` decimal digits are `frac·5^p / 2^(k−p)`. That product is at most 93 bits, so it's held exactly in two 64-bit halves (32-bit ARM GCC has no `__int128`).
3. The shifted-out bits decide rounding exactly, with ties to even.

**Tests.** The host tests compare it byte-for-byte with glibc `snprintf`:
- flags, widths and length modifiers
- 26,000 exact decimal ties
- subnormals
- 200,000 random doubles at every supported precision

Documented limits: `|x| < 2^64`, and precision ≤ 17.

**What the CI check verifies.** [`check_embedded.sh`](../scripts/check_embedded.sh) checks the firmware image as well as the libraries:
- no `malloc`, `_sbrk` or newlib printf is linked in
- no function of ours calls a double-precision routine (it walks the disassembly's call sites, because libgcc bundles several helpers in one object, so their mere presence proves nothing)

The one allowed call is `__aeabi_f2d`, the float-to-double promotion C requires when a `float` is passed to `printf`.

## Fault reporting
HardFault, MemManage, BusFault and UsageFault all go to one handler:
1. It picks MSP or PSP from `EXC_RETURN`.
2. It reads the stacked frame and the SCB fault status registers.
3. It prints them over the console, with the `CFSR` bits decoded.
4. It lights the red LED and halts.

Pressing the user button in `blinky` executes `udf #0`. The output below is from Renode:

```
*** FAULT: HardFault (exception 3) ***
pc 0x08000804  lr 0x08000805  xpsr 0xa1000000
r0 0x40004400  r1 0x0000000a  r2 0x00000008  r3 0x80000000  r12 0x00000005
cfsr 0x00010000  hfsr 0x40000000  FORCED UNDEFINSTR
```

`arm-none-eabi-addr2line -e blinky.elf 0x08000804` resolves to `fault_demo` at `main.c:17`, the `udf` instruction.

## FreeRTOS and the flight loops
[app/flight](../firmware/app/flight/) runs the control loops as FreeRTOS tasks, released by the 1 kHz kernel tick with `vTaskDelayUntil`:

| Task | Rate | Priority | Stack (words) | Work per iteration |
|---|---|---|---|---|
| `rate` | 1000 Hz | 6 | 512 | IMU read over SPI, then rate PID + mixer (`qr_ctrl_rate_step`) |
| `attitude` | 250 Hz | 5 | 384 | quaternion attitude P with tilt priority, collective thrust |
| `position` | 50 Hz | 4 | 512 | position P / velocity PI → force and attitude setpoint |
| `baro` | 25 Hz | 3 | 384 | barometer read over I2C, altitude |
| `stress` | 100 Hz | 2 | 128 | off unless the button or the shell turns it on (see below) |
| `telemetry` | 1 Hz | 1 | 768 | timing report, sensor readings, CPU load, stack headroom |
| `cli` | polls every 10 ms | 1 | 512 | command shell on the console |

**Configuration** ([FreeRTOSConfig.h](../firmware/rtos/FreeRTOSConfig.h)):
- **Memory:** static allocation only; dynamic allocation is off, so there's no FreeRTOS heap.
- **Overflow checking:** stack-overflow check method 2.
- **Run-time stats:** from the DWT cycle counter, extended to 64 bits.
- **Interrupt priorities:** the kernel runs at the lowest; `configMAX_SYSCALL_INTERRUPT_PRIORITY` is 5. Failures report through the console like faults: `configASSERT` prints file and line, and the overflow hook prints the task name.
- **Who owns SysTick:** the kernel does. Its tick hook drives the firmware's millisecond and 64-bit cycle time base, while bare-metal apps link [systick.c](../firmware/bsp/stm32f407/systick.c) instead.

**Data flow.** The loops pass data through single-slot mailboxes: length-1 queues written with `xQueueOverwrite` and read with `xQueuePeek`.
- position → attitude: attitude setpoint and force
- attitude → rate: rate setpoint and thrust
- rate → actuators: rotor speeds

A loop always reads the latest output of the slower loop above it, and never blocks on it.

### Timing instrumentation
Each iteration records three DWT timestamps, and [loop_stats](../firmware/lib/loopstats/loop_stats.h) accumulates them:

| Timestamp | Meaning |
|---|---|
| release | when the iteration should have started: the instant SysTick reached zero, back-computed in the tick hook from `SysTick->VAL` |
| start | first line of the task body |
| end | after its outputs are written |

From these it reports:
- **period:** start-to-start time
- **jitter:** period minus nominal, as RMS and max
- **release latency:** release → start, which covers interrupt entry, the kernel's tick work, and the context switch
- **execution time:** start → end
- **misses:** iterations late by half a period, or longer than one period

The telemetry task prints one line per loop each second:

```
time 3 s
loop rate     1000 Hz  period  1000.00 us  jitter rms 0.41 max 1.25 us  latency mean 1.71 max 2.76 us  exec mean 10.73 max 10.75 us  miss 0
loop attitude  250 Hz  period  3999.98 us  jitter rms 0.20 max 0.75 us  latency mean 13.68 max 14.38 us  exec mean 7.93 max 8.25 us  miss 0
loop position   50 Hz  period 19999.91 us  jitter rms 0.17 max 0.62 us  latency mean 24.25 max 25.01 us  exec mean 7.84 max 8.12 us  miss 0
cpu  telemetry 0.0%  IDLE 98.5%  rate 1.2%  attitude 0.3%  stress 0.0%  position 0.1%
stack free  telemetry 575  IDLE 107  rate 391  attitude 239  stress 98  position 387 words
```

### Results (60 s in Renode)
| Loop | Iterations | Jitter RMS / max | Release latency mean / max | Exec mean / max | Misses |
|---|---|---|---|---|---|
| rate, 1 kHz | 60,000 | **0.53 / 1.88 µs** | **1.74 / 3.38 µs** | 10.7 / 10.8 µs | 0 |
| attitude, 250 Hz | 15,000 | 0.69 / 1.50 µs | 15.2 / 16.4 µs | 8.0 / 8.3 µs | 0 |
| position, 50 Hz | 3,000 | 0.34 / 1.00 µs | 26.4 / 27.0 µs | 7.9 / 8.1 µs | 0 |
| baro, 25 Hz | 1,500 | 0.28 / 1.00 µs | 36.9 / 37.5 µs | 44.9 / 52.3 µs | 0 |

All 60,000 IMU reads and 1,500 barometer reads succeeded. CPU is 98.1% idle. Every task keeps at least 62% of its stack unused; the tightest is `attitude`, with 239 of 384 words free.

**Reading the latency numbers:**
- **Release latency stacks up down the priority order.** Every tick that releases the attitude loop also releases the rate loop, which runs first. So attitude latency ≈ rate execution + rate latency + a context switch, and position waits for both.
- **The rate loop's own latency ranges from 1.7 to 2.8 µs.** The longer case is the tick that also releases the slower loops: the kernel moves more tasks to the ready list before switching. That's also most of the rate loop's 1.25 µs max jitter.
- **The rate loop's execution time includes the 14-byte IMU read.** In Renode an SPI transfer takes no emulated time, so only the driver's instructions count. On hardware, 15 bytes at 5.25 MHz is about 23 µs of polling, which would make the read the largest part of the rate loop and makes it the first candidate for DMA. The slower loops' execution time includes a synthetic state's six `sinf`/`cosf` calls.

**Controller cost.** At boot the firmware times each controller step over 200 calls:

| Step | Cycles per call |
|---|---|
| Rate PID + mixer | 932 |
| Attitude P (tilt priority) | 651 |
| Position P / velocity PI | 777 |
| Geometric SO(3) torque law + mixer | 1128 |

The geometric attitude law replaces both cascaded attitude stages, and both designs cost about the same per millisecond:
- **Cascaded:** 932 + 651/4 ≈ 1095 cycles, because the attitude P runs only every 4 ms.
- **Geometric:** 1128 cycles, because its torque law runs every 1 ms.

**What these numbers are.** Renode retires one instruction per cycle and models no flash wait states, pipeline stalls or bus contention. On the real STM32F407, cycle counts will be higher: for example 14 cycles for an FPU divide, and stalls on flash-cache misses. Treat the counts as a lower bound and as a regression baseline, not as a hardware measurement.

### Checking the instrument
A timing meter that reports small numbers is only useful if it would also report large ones. Pressing the user button turns on the `stress` task:
1. On every 10th tick it spins, preemptibly, until 20 µs before the next tick.
2. It then holds a `taskENTER_CRITICAL` section for 50 µs. That masks SysTick, so the next tick, and the rate loop it releases, run about 30 µs late.

With it on, the report shows exactly that:

| Rate loop | Normal | Stress on |
|---|---|---|
| Release latency, max | 2.76 µs | 31.9 µs |
| Jitter, max | 1.25 µs | 30.3 µs |
| Misses | 0 | 0 |

The stress task shows as 10.1% CPU, its spin-wait. It's the cost a 50 µs critical section anywhere in the firmware imposes on the 1 kHz loop.

## IMU: LSM6DSO over SPI
The IMU is an ST LSM6DSO (3-axis gyro plus accelerometer), wired the way the Discovery board wires its motion sensor:
- **SPI1:** PA5 SCK, PA6 MISO, PA7 MOSI, all AF5
- **Chip select:** a GPIO on PE3
- **INT1:** PE0

The [SPI driver](../firmware/bsp/stm32f407/spi.c) is a polled master. It runs mode 3 at 5.25 MHz: APB2 / 16, the fastest divider under the sensor's 10 MHz limit. Every wait for a flag is bounded, so a dead bus returns an error instead of hanging the loop. The board code latches chip select high before PE3 becomes an output, so the sensor never sees a glitch at boot.

[The driver](../firmware/drivers/lsm6dso/lsm6dso.h) is portable C behind a transfer callback (one chip-select-framed transaction):

| Step | What it does |
|---|---|
| Identify | reads `WHO_AM_I` and refuses anything but `0x6C`, before writing a single register |
| Reset | sets `SW_RESET` and polls, with a bound, until the bit clears |
| Configure | `CTRL3_C` = BDU + address auto-increment; gyro and accelerometer at 1666 Hz, ±2000 dps and ±16 g; gyro data-ready on INT1 |
| Verify | reads every configuration register back and fails on any mismatch |
| Read | one 15-byte transaction from `OUT_TEMP_L`: temperature, gyro and accelerometer. Converted to rad/s, m/s² and °C with the datasheet sensitivities. |

`CTRL4_C.I2C_disable` stays at its reset value. The IMU is alone on its SPI bus, so its I2C interface never sees another device's traffic.

**Host tests** ([test_lsm6dso.cpp](../firmware/drivers/lsm6dso/test/test_lsm6dso.cpp)) run the driver against a fake device. The fake implements the datasheet's SPI protocol: R/W bit, address auto-increment, a read-only `WHO_AM_I`, and a reset that clears itself after a few polls. They cover:
- the exact configuration bytes, including the accelerometer full-scale field, whose codes are not in range order
- datasheet sensitivities at every full scale
- refusing a wrong or absent part without writing to it
- a reset timeout
- a lost write caught by verification
- bus errors
- burst framing and the SI conversion

**In Renode** the board file attaches Renode's `LSM6DSO_IMU` model to SPI1 through an `SPIMultiplexer`, driven by PE3. The model drops one bit the silicon keeps: `CTRL3_C.BDU`. The driver's read-back verification caught this on the first boot. Rather than weaken the check, [quadrotor_f4.repl](../firmware/renode/quadrotor_f4.repl) adds two documented register hooks that keep the bit, so the firmware stays exactly what would run on hardware.

## Barometer: LPS25HB over I2C
The barometer is an ST LPS25HB on I2C1, wired to the Discovery's I2C1 pins: PB6 SCL and PB9 SDA, open drain, at 400 kHz. Before handing the pins to the peripheral, the board code checks whether SDA is held low, which happens when the MCU reset in the middle of a transfer and a sensor is still driving the bus. If it is, the code clocks SCL up to nine times as a GPIO so the sensor can finish its byte and release the line.

**The [I2C driver](../firmware/bsp/stm32f407/i2c.c)** is a polled master for the F4's I2C peripheral. That peripheral needs particular ACK/POS/STOP sequences to end a read, and the driver follows RM0090 §27.3.3 for reads of 1, 2 and more than 2 bytes, with the timing-critical steps done with interrupts off. A NACK, bus error, lost arbitration or timeout ends the transfer with a STOP and an error code, and every wait is bounded.

**[The driver](../firmware/drivers/lps25hb/lps25hb.h)** follows the IMU driver's discipline:

| Step | What it does |
|---|---|
| Identify | reads `WHO_AM_I` and refuses anything but `0xBD`, before writing anything |
| Reset | sets `SWRESET` and polls, with a bound, until it clears |
| Configure | 25 Hz continuous with block data update; internal averaging of 32 pressure and 16 temperature samples (`RES_CONF` = 0x05, the setting ST's AN4672 gives for 25 Hz; the reset default is too slow for that rate) |
| Verify | reads both configuration registers back. On a mismatch it records the register and both values, and the firmware prints them at boot. |
| Read | one 6-byte burst from `STATUS_REG`: new-data flags, 24-bit two's-complement pressure (4096 LSB per hPa), temperature (480 LSB per °C, +42.5 °C) |

The burst sets bit 7 of the sub-address. That's this sensor's I2C auto-increment flag: without it the chip would return `STATUS_REG` six times. The fake device in the [host tests](../firmware/drivers/lps25hb/test/test_lps25hb.cpp) enforces this.

**Altitude** is computed from the ISA troposphere model, the same one the simulator's barometer uses: `h = 44330.77 (1 − (p/p0)^0.190263)`. The reference `p0` is the first reading after boot, or the next one after the shell's `baro zero` command.

## Console: DMA transmit, interrupt receive and a shell
[serial.c](../firmware/bsp/stm32f407/serial.c) buffers both directions of USART2 through [ringbuf](../firmware/lib/ringbuf/ringbuf.h): a lock-free single-producer/single-consumer ring with free-running indices. Its host tests include two threads moving 2 million bytes through a 64-byte ring with no lock, checking every byte.

- **Transmit.** `console_printf` formats a whole line on the stack, expands `\n` to `\r\n`, and copies it into a 2 KB ring in one short interrupts-off section, then returns. DMA1 stream 6 sends the ring's longest contiguous run straight from the buffer, and its transfer-complete interrupt starts the next run. As a result:
  - no task ever waits for the UART
  - lines from different tasks never interleave, because writes are all-or-nothing
  - a full ring drops the line and counts it
- **Interrupt priority.** The DMA interrupt runs at NVIC priority 4. That's above FreeRTOS's masking level, so output keeps flowing even while the kernel has interrupts masked. That's safe because the handler never calls the kernel.
- **Faults.** A fault or a failed assert switches the console to polled output, after first sending whatever was still queued, so the last lines before a crash aren't lost.
- **Receive.** The USART receive interrupt pushes each byte into a 256-byte ring, and overruns and drops are counted. Circular-mode DMA would suit a fast stream on the silicon, but Renode's DMA model has no circular mode and drops the bytes that arrive at the wrap (see the notes below). A console doesn't need it.

**The shell** ([cli.c](../firmware/app/flight/cli.c)) is a low-priority task that reads the receive ring every 10 ms, echoes, supports backspace, and caps lines at 63 characters. Its commands:

| Command | Does |
|---|---|
| `help` | lists the commands |
| `version` | firmware and FreeRTOS versions |
| `stats` | console counters (dropped, truncated, DMA errors, receive overruns and drops) and sensor-bus read/error counts |
| `sensors` | the latest IMU and barometer readings |
| `baro zero` | takes the next barometer reading as altitude zero |
| `stress on` / `stress off` | the interrupt-latency disturbance from [Checking the instrument](#checking-the-instrument) |
| `flood N` | prints N lines as fast as possible and reports how many bytes the ring dropped |
| `reset` | software reset through `SCB_AIRCR.SYSRESETREQ` |

## Where Renode differs from the silicon
The tests found each of these gaps. The firmware is written for the silicon, and the workarounds live in the emulation layer, in [quadrotor_f4.repl](../firmware/renode/quadrotor_f4.repl) and [common.resource](../firmware/renode/tests/common.resource), except where noted.

| Gap | Found by | Handling |
|---|---|---|
| The LSM6DSO model drops `CTRL3_C.BDU` | the IMU driver's read-back check | register hooks in the board file keep the bit |
| ...and ignores what BDU does: the model latches samples on its own data-rate timer, which can fire mid-burst and tear a 16-bit output (up to 256 LSB) | the HIL sensor cross-check in CI (one 17.4 dps gyro glitch in a noisy hover) | with BDU set, reading `OUT_TEMP_L` snapshots the output block, and the rest of the burst reads the snapshot |
| The LPS25HB model drops `RES_CONF.AVGT` | the barometer driver's read-back check (it reported `0x10 read 0x01 after writing 0x05`) | register hooks keep the field |
| The STM32 DMA model ignores circular mode. Streams that wait for peripheral requests stop at the end of the buffer with no transfer-complete, and drop the bytes that arrive then. | console tests: the shell went deaf after 256 bytes of input | receive uses the interrupt instead of DMA (a firmware change, but also the simpler design for a console) |
| Peripherals sync with the CPU once per quantum, and the I2C model acts at those sync points. With the default quantum, the timer interrupts of a CPU busy on an I2C transfer arrived up to 147 µs late, and I2C reads looked 7× slower than they are. | the 60 s timing run: rate-loop latency 147 µs instead of 3 µs | a 10 µs quantum in every test and in the interactive script (about 2% slower). Confirmed as the emulator, not the firmware: the spikes disappear with a finer quantum, or with no I2C traffic, and persist with every interrupt-masking section removed; a plain 340 µs register-polling loop doesn't cause them. |
| SPI transfers and I2C bus bits take no emulated time | — | documented: on silicon the IMU read is ~23 µs and the barometer read ~225 µs |
| The RCC model doesn't set the software-reset flag | the reset test | the test checks the reboot, not the reported cause |
| A reset request needs a `reset` macro to reload the image | the reset test | defined when the board boots |
| The UART model loses a received byte when a DMA burst reaches its transmit register mid-reception, and never raises ORE; socket-terminal bytes can arrive mid-step | the HIL link, once telemetry and the estimator were added (CRC errors, no overruns) | frames injected through the monitor while paused; the rate task transmits right after the command, between frames ([hil.md](hil.md#what-the-emulator-taught-along-the-way)) |
| The UART model turns BRR into a baud rate assuming an 8 MHz peripheral clock, and paces bytes at that rate: the console's 115200 baud ran at 21917, and the bridge's 2 Mbaud at 382 kbaud | the HIL link: every reply ~2.5 ms late | the board file gives USART2/3 their real 42 MHz clock |

## The emulated board
[quadrotor_f4.repl](../firmware/renode/quadrotor_f4.repl) builds on Renode's stock STM32F4 description. It adds what the real part and this firmware need:

| Addition | Why |
|---|---|
| 64 KB CCM at `0x10000000` | The stock model omits it, and the main stack lives there. |
| SysTick at 168 MHz | The stock model clocks SysTick at 72 MHz whatever the firmware configures, so a 1 ms tick would really be 2.3 ms. |
| DWT cycle counter at 168 MHz | Missing from the stock model. It's needed for loop-timing and jitter measurements. |
| Four user LEDs (PD12–15), user button (PA0) | Discovery board I/O, used by the tests |
| LSM6DSO IMU on SPI1, chip select on PE3, INT1 on PE0 | The IMU the flight firmware reads (see above) |
| LPS25HB barometer on I2C1 at `0x5C` | The barometer (see above). [quadrotor_f4_mcu.repl](../firmware/renode/quadrotor_f4_mcu.repl) is the same board without either sensor, for the missing-sensor tests. |

Renode models the RCC handshakes, so the HSE and PLL start-up path runs as it would on hardware.

## Tests
[blinky.robot](../firmware/renode/tests/blinky.robot) runs in the CI `firmware` job with `renode-test`. It boots the ELF on the emulated board and checks four things:

| Test | Checks |
|---|---|
| Boot banner | version, `SYSCLK 168 MHz from HSE+PLL, APB1 42 MHz, APB2 84 MHz`, reset cause |
| Heartbeat | the green LED blinks at 2 Hz (250 ms on, 250 ms off, ±2%) |
| SysTick vs DWT | cycles counted per SysTick millisecond are within 0.1% of 168,000 (measured: 167,993–167,999) |
| Fault report | after a button press: `HardFault`, `CFSR = UNDEFINSTR`, `HFSR = FORCED`, red LED on |

[flight.robot](../firmware/renode/tests/flight.robot) checks the RTOS firmware:

| Test | Checks |
|---|---|
| Scheduler start | controller benchmark line; `FreeRTOS V11.3.3, tick 1000 Hz` with the four loops |
| Loop timing | each loop's iteration count is within 1 of its rate; jitter max < 5 µs; release latency max < 5 / 25 / 40 / 60 µs (rate / attitude / position / baro); no misses |
| Headroom | idle > 90%; every task has at least 64 words of stack left |
| Injected critical section | with the stress task on, rate latency max and jitter max both land between 25 and 40 µs, with no misses |

[imu.robot](../firmware/renode/tests/imu.robot) checks the IMU path, injecting values into the sensor model:

| Test | Checks |
|---|---|
| Identify and configure | the boot line (`WHO_AM_I 0x6c`, SPI at 5250 kHz, 1666 Hz, ±2000 dps, ±16 g); the device's registers read from the device side (`CTRL1_XL 0x84`, `CTRL2_G 0x8C`, `CTRL3_C 0x44`, `INT1_CTRL 0x02`); both sensors powered on |
| Read injected values | two sets of gyro, accelerometer and temperature values, including negative and near-full-scale ones; the firmware's readings must match to within 1 LSB + 0.1%, with no read errors |
| Full-scale saturation | 2500 / −3000 dps and ±20 g read as ±2293.7 dps and ±15.99 g, never a wrapped sign |
| Missing IMU | the board without the sensor: `init failed: wrong WHO_AM_I (0x00)`, and the loops keep running with no misses |

[baro.robot](../firmware/renode/tests/baro.robot) checks the barometer path:

| Test | Checks |
|---|---|
| Identify and configure | the boot line (`WHO_AM_I 0xbd`, I2C at 400 kHz, 25 Hz, 32/16 averaging) |
| Read injected values | 1013.25 hPa / 21.5 °C, then a cold low-pressure 987.4 hPa / −12.75 °C, each within 0.01; the altitude change of 217.44 m that ISA gives for that drop, within 5 cm |
| Altitude changes | a 1.2 hPa drop reads as +10.0 m, and the shell's `baro zero` re-references it to 0 |
| Missing barometer | the board without it: `init failed: bus error / no acknowledge`, and the loops keep running with no misses |

[console.robot](../firmware/renode/tests/console.robot) checks the console and shell:

| Test | Checks |
|---|---|
| Commands | `version`, `help`, `sensors`, and an unknown command answered with a hint |
| Receive past the ring | 41 commands (~450 bytes, nearly twice the receive ring) each answered |
| Overlong line | an 80-character line is refused with `line too long (max 63 characters)`, and the shell keeps working |
| Output under load | `flood 3000`: 150 kB, 73 times the transmit ring, queued while the telemetry task also prints. The first, middle and last lines arrive, and 0 bytes are dropped. |
| Software reset | `reset` reboots the board: the banner and scheduler come back |

All five suites boot through [common.resource](../firmware/renode/tests/common.resource), which sets the 10 µs quantum and the reset macro.

## Build and run
```bash
git submodule update --init                            # FreeRTOS kernel
cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
cmake --build build/fw                                 # build/fw/app/{blinky,flight}/*.{elf,bin,hex,map}
scripts/check_embedded.sh --allow-float-promotion build/fw/app/blinky/blinky.elf build/fw/app/flight/flight.elf

renode -e '$elf=@build/fw/app/flight/flight.elf; include @firmware/renode/quadrotor.resc; start'
renode-test firmware/renode/tests/*.robot     # needs Renode's tests/requirements.txt (pip)
```
