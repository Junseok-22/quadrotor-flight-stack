*** Settings ***
Documentation       Shared setup for the firmware's Renode tests: board files, firmware
...                 images, and how the emulated board is booted.

*** Variables ***
${BLINKY_ELF}       ${CURDIR}/../../../build/fw/app/blinky/blinky.elf
${FLIGHT_ELF}       ${CURDIR}/../../../build/fw/app/flight/flight.elf
${BOARD}            ${CURDIR}/../quadrotor_f4.repl
${MCU_ONLY}         ${CURDIR}/../quadrotor_f4_mcu.repl
${UART}             sysbus.usart2
# Renode synchronises its peripherals with the CPU once per quantum, and its I2C model acts
# at those sync points: with the default quantum, the timer interrupts of a CPU busy on an
# I2C transfer arrive up to ~150 us late. That is the emulator (on silicon a lower-priority
# task can't delay SysTick); a 10 us quantum removes it for ~2% emulation speed.
${QUANTUM}          0.00001

*** Keywords ***
Boot Board
    [Arguments]                 ${elf}    ${platform}=${BOARD}
    Execute Command             mach create "quadrotor"
    Execute Command             machine LoadPlatformDescription @${platform}
    Execute Command             emulation SetGlobalQuantum "${QUANTUM}"
    Execute Command             sysbus LoadELF @${elf}
    # What a reset request (SYSRESETREQ) does: reload the image.
    Execute Command             macro reset "sysbus LoadELF @${elf}"
    Create Terminal Tester      ${UART}    defaultPauseEmulation=true
