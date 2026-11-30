*** Comments ***
LPS25HB barometer driver over I2C on the emulated board: identification and configuration,
pressure and temperature injected into the sensor model, altitude, and a missing sensor.
Run from the repository root after building the firmware (build/fw):
    renode-test firmware/renode/tests/baro.robot
Expected text must not contain "=" (Renode's keyword layer reads it as a named argument)
or two spaces in a row (Robot's argument separator): use " +" in regexes or ${SPACE*2}.

*** Settings ***
Resource            common.resource

*** Variables ***
${BARO}             sysbus.i2c1.baro
${F}                (-?[0-9]+\\.[0-9]+)
${BARO_LINE}        baro +pressure ${F} hPa +temp ${F} C +alt ${F} m +reads ([0-9]+) errors ([0-9]+)

*** Keywords ***
Boot
    [Arguments]                 ${platform}=${BOARD}
    Boot Board                  ${FLIGHT_ELF}    ${platform}

Set Weather
    [Arguments]                 ${hpa}    ${celsius}
    Execute Command             ${BARO} Pressure ${hpa}
    Execute Command             ${BARO} Temperature ${celsius}

Next Baro Report Should Read
    [Arguments]                 ${hpa}    ${celsius}    ${alt_m}    ${alt_tol}=0.05
    ${m}=                       Wait For Line On Uart    ${BARO_LINE}    treatAsRegex=true
    # 1 LSB is 1/4096 hPa and 1/480 degC; the report rounds to 0.01.
    Should Be True              abs(${m.Groups[0]} - ${hpa}) <= 0.01    pressure ${m.Groups[0]} hPa, injected ${hpa}
    Should Be True              abs(${m.Groups[1]} - ${celsius}) <= 0.01    temperature ${m.Groups[1]} C, injected ${celsius}
    Should Be True              abs(${m.Groups[2]} - ${alt_m}) <= ${alt_tol}    altitude ${m.Groups[2]} m, expected ${alt_m}
    Should Be Equal As Integers    ${m.Groups[4]}    0

*** Test Cases ***
Should Identify And Configure The Barometer
    Boot
    Wait For Line On Uart       baro: LPS25HB (WHO_AM_I 0xbd) on I2C1 at 400 kHz: 25 Hz, averaging 32 P / 16 T

Should Read Injected Pressure And Temperature
    Boot
    Set Weather                 1013.25    21.5
    Wait For Line On Uart       time 1 s
    Next Baro Report Should Read    1013.25    21.5    0
    # Low pressure system, cold: the first reading stays the altitude reference.
    Set Weather                 987.4    -12.75
    Wait For Line On Uart       time 2 s
    # ISA: 1013.25 -> 987.4 hPa is 44330.77 (1 - (987.4 / 1013.25)^0.190263) = 217.44 m up.
    Next Baro Report Should Read    987.4    -12.75    217.44    0.05

Should Measure Altitude Changes
    # ISA near sea level: 1.2 hPa is 10 m. A climb, then the reference is re-zeroed.
    Boot
    Set Weather                 1013.25    20
    Wait For Line On Uart       time 1 s
    Execute Command             ${BARO} Pressure 1012.05
    Wait For Line On Uart       time 2 s
    Next Baro Report Should Read    1012.05    20    10.0    0.1
    # Type at a quiet point, after the telemetry block (as the console tests do). In CI's
    # portable Renode a command typed mid-block was lost; not reproduced locally, open.
    Wait For Line On Uart       stack free
    Write Line To Uart          baro zero    waitForEcho=false
    Wait For Line On Uart       baro: altitude zero at the next reading
    Wait For Line On Uart       time 3 s
    Next Baro Report Should Read    1012.05    20    0

Should Report A Missing Barometer And Keep Flying
    Boot                        ${MCU_ONLY}
    Wait For Line On Uart       baro: init failed: bus error / no acknowledge; flying without barometer
    Wait For Line On Uart       time 2 s
    Wait For Line On Uart       loop rate +1000 Hz .* miss 0    treatAsRegex=true
    Wait For Line On Uart       baro${SPACE*2}offline
