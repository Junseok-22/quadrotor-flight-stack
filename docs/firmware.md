# Firmware

Bare-metal firmware for an STM32F407 (Cortex-M4F, 168 MHz) on the STM32F4 Discovery pinout. There's no vendor HAL: the register map, startup code and drivers are in this repository. The firmware runs in [Renode](https://renode.io) on an emulated board, and CI tests it there.

Current state: board bring-up.
- **Done:** clock tree, time base, console with a heap-free printf, fault reporting, and a blinky app.
- **Next:** FreeRTOS with the 1 kHz / 250 Hz / 50 Hz flight loops, the SPI IMU and I2C barometer drivers, and a bridge that feeds the C++ simulator's sensor data into the emulated board.

## Layout
| Dir | Contents |
|---|---|
| [`bsp/stm32f407/`](../firmware/bsp/stm32f407/) | Register map, startup and vector table, clock tree, GPIO, UART, SysTick and DWT time base, board pinout, linker script |
| [`sys/`](../firmware/sys/) | Console (`console_printf`) and the fault reporter |
| [`lib/fmt/`](../firmware/lib/fmt/) | `qr_fmt`, the heap-free printf. Also built and unit-tested on the host. |
| [`app/blinky/`](../firmware/app/blinky/) | Bring-up app: boot banner, heartbeat LED, timing check, fault demo |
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

## The emulated board
[quadrotor_f4.repl](../firmware/renode/quadrotor_f4.repl) builds on Renode's stock STM32F4 description. It adds what the real part and this firmware need:

| Addition | Why |
|---|---|
| 64 KB CCM at `0x10000000` | The stock model omits it, and the main stack lives there. |
| SysTick at 168 MHz | The stock model clocks SysTick at 72 MHz whatever the firmware configures, so a 1 ms tick would really be 2.3 ms. |
| DWT cycle counter at 168 MHz | Missing from the stock model. It's needed for loop-timing and jitter measurements. |
| Four user LEDs (PD12–15), user button (PA0) | Discovery board I/O, used by the tests |

Renode models the RCC handshakes, so the HSE and PLL start-up path runs as it would on hardware.

## Tests
[blinky.robot](../firmware/renode/tests/blinky.robot) runs in the CI `firmware` job with `renode-test`. It boots the ELF on the emulated board and checks four things:

| Test | Checks |
|---|---|
| Boot banner | version, `SYSCLK 168 MHz from HSE+PLL, APB1 42 MHz, APB2 84 MHz`, reset cause |
| Heartbeat | the green LED blinks at 2 Hz (250 ms on, 250 ms off, ±2%) |
| SysTick vs DWT | cycles counted per SysTick millisecond are within 0.1% of 168,000 (measured: 167,993–167,999) |
| Fault report | after a button press: `HardFault`, `CFSR = UNDEFINSTR`, `HFSR = FORCED`, red LED on |

## Build and run
```bash
cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
cmake --build build/fw                                 # build/fw/app/blinky/blinky.{elf,bin,hex,map}
scripts/check_embedded.sh --allow-float-promotion build/fw/app/blinky/blinky.elf

renode -e '$elf=@build/fw/app/blinky/blinky.elf; include @firmware/renode/quadrotor.resc; start'
renode-test firmware/renode/tests/blinky.robot         # needs Renode's tests/requirements.txt (pip)
```
