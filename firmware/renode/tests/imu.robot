*** Comments ***
LSM6DSO IMU driver on the emulated board: identification, configuration as seen from the
device side, data read over SPI against values injected into the sensor model, full-scale
saturation, and a board with the IMU missing.
Run from the repository root after building the firmware (build/fw):
    renode-test firmware/renode/tests/imu.robot
Expected text must not contain "=" (Renode's keyword layer reads it as a named argument)
or two spaces in a row (Robot's argument separator): use " +" in regexes or ${SPACE*2}.

*** Variables ***
${ELF}              ${CURDIR}/../../../build/fw/app/flight/flight.elf
${BOARD}            ${CURDIR}/../quadrotor_f4.repl
${MCU_ONLY}         ${CURDIR}/../quadrotor_f4_mcu.repl
${UART}             sysbus.usart2
${IMU}              sysbus.spi1.spi1Cs.imu
${F}                (-?[0-9]+\\.[0-9]+)
${IMU_LINE}         imu +gyro ${F} ${F} ${F} dps +accel ${F} ${F} ${F} g +temp ${F} C +reads ([0-9]+) errors ([0-9]+)
# One LSB at the configured full scales (+-2000 dps, +-16 g), plus 0.1% for the model's
# exact 2^15/full-scale encoding against the datasheet's rounded sensitivity.
${GYRO_LSB}         0.07
${ACCEL_LSB}        0.000488

*** Keywords ***
Boot
    [Arguments]                 ${platform}=${BOARD}
    Execute Command             mach create "quadrotor"
    Execute Command             machine LoadPlatformDescription @${platform}
    Execute Command             sysbus LoadELF @${ELF}
    Create Terminal Tester      ${UART}    defaultPauseEmulation=true

Inject
    [Arguments]                 ${gx}    ${gy}    ${gz}    ${ax}    ${ay}    ${az}    ${temp}
    Execute Command             ${IMU} DefaultAngularRateX ${gx}
    Execute Command             ${IMU} DefaultAngularRateY ${gy}
    Execute Command             ${IMU} DefaultAngularRateZ ${gz}
    Execute Command             ${IMU} DefaultAccelerationX ${ax}
    Execute Command             ${IMU} DefaultAccelerationY ${ay}
    Execute Command             ${IMU} DefaultAccelerationZ ${az}
    Execute Command             ${IMU} Temperature ${temp}

Should Be Within
    [Arguments]                 ${got}    ${want}    ${lsb}    ${what}
    Should Be True              abs(${got} - (${want})) <= ${lsb} + 0.001 * abs(${want})
    ...                         ${what}: read ${got}, injected ${want}

Next IMU Report Should Read
    [Arguments]                 ${gx}    ${gy}    ${gz}    ${ax}    ${ay}    ${az}    ${temp}
    ${m}=                       Wait For Line On Uart    ${IMU_LINE}    treatAsRegex=true
    Should Be Within            ${m.Groups[0]}    ${gx}    ${GYRO_LSB}    gyro x
    Should Be Within            ${m.Groups[1]}    ${gy}    ${GYRO_LSB}    gyro y
    Should Be Within            ${m.Groups[2]}    ${gz}    ${GYRO_LSB}    gyro z
    Should Be Within            ${m.Groups[3]}    ${ax}    ${ACCEL_LSB}    accel x
    Should Be Within            ${m.Groups[4]}    ${ay}    ${ACCEL_LSB}    accel y
    Should Be Within            ${m.Groups[5]}    ${az}    ${ACCEL_LSB}    accel z
    Should Be Within            ${m.Groups[6]}    ${temp}    0.01    temperature
    Should Be Equal As Integers    ${m.Groups[8]}    0

Register Should Be
    [Arguments]                 ${reg}    ${value}    ${name}
    ${got}=                     Execute Command    ${IMU} ReadByte ${reg}
    Should Be Equal As Integers    ${got.strip()}    ${value}    ${name} reads ${got.strip()}

*** Test Cases ***
Should Identify And Configure The IMU
    Boot
    Wait For Line On Uart       imu: LSM6DSO (WHO_AM_I 0x6c) on SPI1 at 5250 kHz: 1666 Hz, gyro +-2000 dps, accel +-16 g
    # What the firmware wrote, read from the device side of the bus.
    Register Should Be          0x10    0x84    CTRL1_XL (1666 Hz, +-16 g)
    Register Should Be          0x11    0x8C    CTRL2_G (1666 Hz, +-2000 dps)
    Register Should Be          0x12    0x44    CTRL3_C (BDU, auto-increment)
    Register Should Be          0x0D    0x02    INT1_CTRL (gyro data-ready)
    ${g}=                       Execute Command    ${IMU} IsGyroscopePoweredOn
    Should Contain              ${g}    True
    ${a}=                       Execute Command    ${IMU} IsAccelerometerPoweredOn
    Should Contain              ${a}    True

Should Read Injected Rates And Accelerations
    Boot
    Wait For Line On Uart       time 1 s
    Inject                      100    -50    12.5    0    0.5    1    31.5
    Wait For Line On Uart       time 2 s
    Next IMU Report Should Read    100    -50    12.5    0    0.5    1    31.5
    Inject                      -731.4    0.07    1999    -15.5    3.25    -0.001    -12
    Wait For Line On Uart       time 3 s
    Next IMU Report Should Read    -731.4    0.07    1999    -15.5    3.25    -0.001    -12

Should Saturate At Full Scale
    # 32767 LSB: 2293.7 dps and 15.99 g, never a wrapped sign.
    Boot
    Wait For Line On Uart       time 1 s
    Inject                      2500    -3000    0    20    -20    0    25
    Wait For Line On Uart       time 2 s
    Next IMU Report Should Read    2293.69    -2293.76    0    15.990    -15.991    0    25

Should Report A Missing IMU And Keep Flying
    Boot                        ${MCU_ONLY}
    Wait For Line On Uart       imu: init failed: wrong WHO_AM_I (WHO_AM_I 0x00); flying without gyro
    Wait For Line On Uart       time 2 s
    Wait For Line On Uart       loop rate +1000 Hz .* miss 0    treatAsRegex=true
    Wait For Line On Uart       imu${SPACE*2}offline
