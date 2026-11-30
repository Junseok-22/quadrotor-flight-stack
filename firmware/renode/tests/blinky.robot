*** Comments ***
Bring-up firmware on the emulated STM32F407 flight controller board.
Run from the repository root after building the firmware (build/fw):
    renode-test firmware/renode/tests/blinky.robot

# Robot splits arguments on two or more spaces: ${SPACE*2} matches the firmware's
# double-space field separators.

*** Variables ***
${ELF}              ${CURDIR}/../../../build/fw/app/blinky/blinky.elf
${PLATFORM}         ${CURDIR}/../quadrotor_f4.repl
${UART}             sysbus.usart2
${HCLK_PER_MS}      168000

*** Keywords ***
Boot Firmware
    Execute Command             mach create "quadrotor"
    Execute Command             machine LoadPlatformDescription @${PLATFORM}
    Execute Command             sysbus LoadELF @${ELF}
    Create Terminal Tester      ${UART}    defaultPauseEmulation=true

Cycles Per Ms Should Be Close To HCLK
    [Arguments]                 ${line}
    ${cycles}=                  Set Variable    ${line.Groups[0]}
    Should Be True              abs(${cycles} - ${HCLK_PER_MS}) < 0.001 * ${HCLK_PER_MS}
    ...                         DWT counted ${cycles} cycles per SysTick millisecond

*** Test Cases ***
Should Print Boot Banner
    Boot Firmware
    Wait For Line On Uart       quadrotor-fw
    Wait For Line On Uart       clock: SYSCLK 168 MHz from HSE+PLL, APB1 42 MHz, APB2 84 MHz
    Wait For Line On Uart       reset: power-on

Should Blink Heartbeat LED At 2 Hz
    Boot Firmware
    Create LED Tester           sysbus.gpioPortD.greenLed
    Assert LED Is Blinking      testDuration=3    onDuration=0.25    offDuration=0.25    tolerance=0.02

Should Keep SysTick And DWT In Step
    Boot Firmware
    ${l}=    Wait For Line On Uart    uptime 1.000 s${SPACE*2}cycles/ms (\\d+\\.\\d)    treatAsRegex=true
    Cycles Per Ms Should Be Close To HCLK    ${l}
    ${l}=    Wait For Line On Uart    uptime 5.000 s${SPACE*2}cycles/ms (\\d+\\.\\d)    treatAsRegex=true
    Cycles Per Ms Should Be Close To HCLK    ${l}

Should Report A Fault On The Console
    Boot Firmware
    Wait For Line On Uart       uptime 1.000 s
    Execute Command             sysbus.gpioPortA.userButton Press
    Wait For Line On Uart       button: executing an undefined instruction
    Wait For Line On Uart       *** FAULT: HardFault (exception 3) ***
    Wait For Line On Uart       pc 0x
    Wait For Line On Uart       cfsr 0x00010000${SPACE*2}hfsr 0x40000000${SPACE*2}FORCED UNDEFINSTR
    # The tester paused emulation on that line; let the handler run on to the LED.
    Execute Command             emulation RunFor "0.01"
    Create LED Tester           sysbus.gpioPortD.redLed
    Assert LED State            true
