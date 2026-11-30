# Firmware

Bare-metal firmware for an STM32F407 (Cortex-M4F, 168 MHz) on the STM32F4 Discovery pinout. There's no vendor HAL: the register map, startup code and drivers are in this repository. The firmware runs in [Renode](https://renode.io) on an emulated board, and CI tests it there.

Current state:
- **Done:**
  - board bring-up: clock tree, time base, console with a heap-free printf, fault reporting
  - FreeRTOS running the rate, attitude and position loops at 1 kHz, 250 Hz and 50 Hz, with timing instrumentation
  - the LSM6DSO IMU over SPI: my own driver, with the rate loop reading its gyro every millisecond
- **Next:** the I2C barometer driver, and a bridge that feeds the C++ simulator's sensor data into the emulated board. Until the estimator exists, the attitude and position loops run on a synthetic hovering state.

## Layout
| Dir | Contents |
|---|---|
| [`bsp/stm32f407/`](../firmware/bsp/stm32f407/) | Register map, startup and vector table, clock tree, GPIO, UART, SysTick and DWT time base, board pinout, linker script |
| [`sys/`](../firmware/sys/) | Console (`console_printf`) and the fault reporter |
| [`lib/fmt/`](../firmware/lib/fmt/) | `qr_fmt`, the heap-free printf. Also built and unit-tested on the host. |
| [`rtos/`](../firmware/rtos/) | `FreeRTOSConfig.h` and the kernel hooks |
| [`lib/loopstats/`](../firmware/lib/loopstats/) | Loop timing statistics (jitter, latency, execution time). Also unit-tested on the host. |
| [`app/blinky/`](../firmware/app/blinky/) | Bring-up app: boot banner, heartbeat LED, timing check, fault demo |
| [`app/flight/`](../firmware/app/flight/) | Flight firmware: the three control loops as FreeRTOS tasks, plus telemetry |
| [`drivers/lsm6dso/`](../firmware/drivers/lsm6dso/) | LSM6DSO IMU driver. Portable, and unit-tested on the host against a fake device. |
| [`third_party/FreeRTOS-Kernel/`](https://github.com/FreeRTOS/FreeRTOS-Kernel) | FreeRTOS V11.3.3, MIT license (git submodule) |
| [`renode/`](../firmware/renode/) | Board description, interactive script, and Robot Framework tests |
| [`../control/`](../control/) | The flight controllers, cross-compiled from the same sources the simulator runs |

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
`console_printf` formats with [qr_fmt](../firmware/lib/fmt/qr_fmt.h) and writes to USART2 (PA2/PA3, 115200 8N1, polled for now). Newlib's printf was ruled out for three reasons:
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
| `stress` | 100 Hz | 2 | 128 | off unless the button turns it on (see below) |
| `telemetry` | 1 Hz | 1 | 768 | timing report, CPU load, stack headroom |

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
| rate, 1 kHz | 60,000 | **0.41 / 1.25 µs** | **1.71 / 2.76 µs** | 10.7 / 10.8 µs | 0 |
| attitude, 250 Hz | 15,000 | 0.38 / 0.88 µs | 15.1 / 15.9 µs | 8.0 / 8.3 µs | 0 |
| position, 50 Hz | 3,000 | 0.16 / 0.62 µs | 26.0 / 26.4 µs | 7.9 / 8.1 µs | 0 |

All 60,000 IMU reads succeeded. CPU is 98.3% idle. Every task keeps at least 62% of its stack unused; the tightest is `attitude`, with 239 of 384 words free.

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

## The emulated board
[quadrotor_f4.repl](../firmware/renode/quadrotor_f4.repl) builds on Renode's stock STM32F4 description. It adds what the real part and this firmware need:

| Addition | Why |
|---|---|
| 64 KB CCM at `0x10000000` | The stock model omits it, and the main stack lives there. |
| SysTick at 168 MHz | The stock model clocks SysTick at 72 MHz whatever the firmware configures, so a 1 ms tick would really be 2.3 ms. |
| DWT cycle counter at 168 MHz | Missing from the stock model. It's needed for loop-timing and jitter measurements. |
| Four user LEDs (PD12–15), user button (PA0) | Discovery board I/O, used by the tests |
| LSM6DSO IMU on SPI1, chip select on PE3, INT1 on PE0 | The sensor the flight firmware reads (see above). [quadrotor_f4_mcu.repl](../firmware/renode/quadrotor_f4_mcu.repl) is the same board without it, for the missing-IMU test. |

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
| Scheduler start | controller benchmark line; `FreeRTOS V11.3.3, tick 1000 Hz` with the three loops |
| Loop timing | each loop's iteration count is within 1 of its rate; jitter max < 5 µs; release latency max < 5 / 25 / 40 µs (rate / attitude / position); no misses |
| Headroom | idle > 90%; every task has at least 64 words of stack left |
| Injected critical section | with the stress task on, rate latency max and jitter max both land between 25 and 40 µs, with no misses |

[imu.robot](../firmware/renode/tests/imu.robot) checks the IMU path, injecting values into the sensor model:

| Test | Checks |
|---|---|
| Identify and configure | the boot line (`WHO_AM_I 0x6c`, SPI at 5250 kHz, 1666 Hz, ±2000 dps, ±16 g); the device's registers read from the device side (`CTRL1_XL 0x84`, `CTRL2_G 0x8C`, `CTRL3_C 0x44`, `INT1_CTRL 0x02`); both sensors powered on |
| Read injected values | two sets of gyro, accelerometer and temperature values, including negative and near-full-scale ones; the firmware's readings must match to within 1 LSB + 0.1%, with no read errors |
| Full-scale saturation | 2500 / −3000 dps and ±20 g read as ±2293.7 dps and ±15.99 g, never a wrapped sign |
| Missing IMU | the board without the sensor: `init failed: wrong WHO_AM_I (0x00)`, and the loops keep running with no misses |

## Build and run
```bash
git submodule update --init                            # FreeRTOS kernel
cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
cmake --build build/fw                                 # build/fw/app/{blinky,flight}/*.{elf,bin,hex,map}
scripts/check_embedded.sh --allow-float-promotion build/fw/app/blinky/blinky.elf build/fw/app/flight/flight.elf

renode -e '$elf=@build/fw/app/flight/flight.elf; include @firmware/renode/quadrotor.resc; start'
renode-test firmware/renode/tests/*.robot     # needs Renode's tests/requirements.txt (pip)
```
