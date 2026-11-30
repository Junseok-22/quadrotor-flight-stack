*** Comments ***
FreeRTOS flight firmware on the emulated STM32F407 board: loop rates, timing (jitter,
release latency, execution time from the DWT cycle counter), CPU load, stack headroom,
and a check that the timing instrumentation catches an injected disturbance.
Run from the repository root after building the firmware (build/fw):
    renode-test firmware/renode/tests/flight.robot

Timing is Renode's: one instruction per cycle at 168 MHz, so these numbers are a lower
bound on what the hardware will show, not a measurement of it.

# Expected text must not contain "=": Renode's keyword layer reads it as a named argument.

*** Variables ***
${ELF}              ${CURDIR}/../../../build/fw/app/flight/flight.elf
${PLATFORM}         ${CURDIR}/../quadrotor_f4.repl
${UART}             sysbus.usart2
${NUM}              ([0-9]+\\.[0-9]+)
${LOOP_LINE}        loop {name} +([0-9]+) Hz +period +${NUM} us +jitter rms ${NUM} max ${NUM} us +latency mean ${NUM} max ${NUM} us +exec mean ${NUM} max ${NUM} us +miss ([0-9]+)

*** Keywords ***
Boot Flight Firmware
    Execute Command             mach create "quadrotor"
    Execute Command             machine LoadPlatformDescription @${PLATFORM}
    Execute Command             sysbus LoadELF @${ELF}
    Create Terminal Tester      ${UART}    defaultPauseEmulation=true

Wait For Loop Report
    [Arguments]                 ${name}
    ${pattern}=                 Replace String    ${LOOP_LINE}    {name}    ${name}
    ${m}=                       Wait For Line On Uart    ${pattern}    treatAsRegex=true
    ${r}=                       Create Dictionary
    ...                         n=${m.Groups[0]}    jitter_max=${m.Groups[3]}
    ...                         latency_max=${m.Groups[5]}    exec_max=${m.Groups[7]}    miss=${m.Groups[8]}
    RETURN                      ${r}

Loop Should Be On Time
    [Arguments]                 ${r}    ${hz}    ${max_jitter_us}    ${max_latency_us}
    # A window can hold one iteration more or less when the reporter itself is delayed.
    Should Be True              abs(${r}[n] - ${hz}) <= 1    rate ${r}[n] Hz, expected ${hz}
    Should Be True              ${r}[jitter_max] < ${max_jitter_us}    jitter ${r}[jitter_max] us
    Should Be True              ${r}[latency_max] < ${max_latency_us}    latency ${r}[latency_max] us
    Should Be Equal As Integers    ${r}[miss]    0

*** Test Cases ***
Should Start The Scheduler
    Boot Flight Firmware
    Wait For Line On Uart       quadrotor-fw
    Wait For Line On Uart       bench \\(cycles/call\\): rate PID\\+mixer [0-9]+, attitude P [0-9]+, position [0-9]+, geometric SO\\(3\\)\\+mixer [0-9]+    treatAsRegex=true
    Wait For Line On Uart       rtos: FreeRTOS V11.3.3, tick 1000 Hz, loops rate 1000 Hz attitude 250 Hz position 50 Hz

Should Run The Loops At Rate With Low Jitter
    Boot Flight Firmware
    Wait For Line On Uart       time 3 s
    ${rate}=                    Wait For Loop Report    rate
    ${att}=                     Wait For Loop Report    attitude
    ${pos}=                     Wait For Loop Report    position
    # Release latency grows down the priority order: each loop waits for the faster ones.
    Loop Should Be On Time      ${rate}    1000    5    5
    Loop Should Be On Time      ${att}     250     5    25
    Loop Should Be On Time      ${pos}     50      5    40

Should Leave CPU And Stack Headroom
    Boot Flight Firmware
    Wait For Line On Uart       time 3 s
    ${cpu}=                     Wait For Line On Uart    cpu .* IDLE ${NUM}%    treatAsRegex=true
    Should Be True              ${cpu.Groups[0]} > 90    idle only ${cpu.Groups[0]}%
    ${st}=                      Wait For Line On Uart    stack free +telemetry ([0-9]+) +IDLE ([0-9]+) +rate ([0-9]+) +attitude ([0-9]+) +stress ([0-9]+) +position ([0-9]+) words    treatAsRegex=true
    FOR    ${free}    IN    @{st.Groups}
        Should Be True          ${free} >= 64    only ${free} words of stack left
    END

Should Measure An Injected Critical Section
    # The button turns on a background task that masks interrupts for 50 us starting
    # 20 us before every 10th tick: that tick, and the rate loop it releases, run ~30 us
    # late. If the instrumentation is right, the report shows exactly that.
    Boot Flight Firmware
    Wait For Line On Uart       time 2 s
    Execute Command             sysbus.gpioPortA.userButton Press
    Wait For Line On Uart       stress: 50 us critical section across every 10th tick
    Wait For Line On Uart       time 4 s
    ${rate}=                    Wait For Loop Report    rate
    Should Be True              25 < ${rate}[latency_max] < 40    latency ${rate}[latency_max] us
    Should Be True              25 < ${rate}[jitter_max] < 40     jitter ${rate}[jitter_max] us
    Should Be Equal As Integers    ${rate}[miss]    0
