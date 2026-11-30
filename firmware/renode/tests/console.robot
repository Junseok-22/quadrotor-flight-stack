*** Comments ***
The console over DMA on the emulated board: commands typed into the receive ring, more
input than the ring holds, output faster than the line drains, and a software reset.
Run from the repository root after building the firmware (build/fw):
    renode-test firmware/renode/tests/console.robot
Expected text must not contain "=" (Renode's keyword layer reads it as a named argument)
or two spaces in a row (Robot's argument separator): use " +" in regexes or ${SPACE*2}.
Commands are written without waiting for their echo: the shell echoes per character, and
a telemetry line may land in the middle of it.

*** Settings ***
Resource            common.resource

*** Variables ***

*** Keywords ***
Boot
    Boot Board                  ${FLIGHT_ELF}
    Wait For Line On Uart       rtos: FreeRTOS

*** Test Cases ***
Should Answer Commands
    Boot
    Write Line To Uart          version    waitForEcho=false
    Wait For Line On Uart       quadrotor-fw .*, FreeRTOS V11.3.3    treatAsRegex=true
    Write Line To Uart          help    waitForEcho=false
    Wait For Line On Uart       flood +N: print N lines as fast as possible    treatAsRegex=true
    Write Line To Uart          sensors    waitForEcho=false
    Wait For Line On Uart       imu +gyro    treatAsRegex=true
    Write Line To Uart          frobnicate    waitForEcho=false
    Wait For Line On Uart       unknown command 'frobnicate' (try help)

Should Keep Receiving Past The End Of The Receive Buffer
    # 256-byte receive ring: 40 commands of ~10 bytes wrap it several times.
    Boot
    FOR    ${i}    IN RANGE    40
        Write Line To Uart      stress off    waitForEcho=false
        Wait For Line On Uart   stress: off
    END
    Write Line To Uart          stress on    waitForEcho=false
    Wait For Line On Uart       stress: on

Should Reject Overlong Lines
    Boot
    ${long}=                    Evaluate    "x" * 80
    Write Line To Uart          ${long}    waitForEcho=false
    Wait For Line On Uart       line too long (max 63 characters)
    Write Line To Uart          version    waitForEcho=false
    Wait For Line On Uart       quadrotor-fw

Should Not Lose Or Reorder Output Under Load
    # 3000 lines of 50 bytes (150 kB), far more than the 2 kB transmit ring, queued as fast as the
    # task can format them while the telemetry task prints too.
    Boot
    Write Line To Uart          flood 3000    waitForEcho=false
    Wait For Line On Uart       flood 00000 abcdefghijklmnopqrstuvwxyz0123456789
    Wait For Line On Uart       flood 01500 abcdefghijklmnopqrstuvwxyz0123456789
    Wait For Line On Uart       flood 02999 abcdefghijklmnopqrstuvwxyz0123456789
    Wait For Line On Uart       flood: 3000 lines, 0 bytes dropped

Should Reset On Command
    Boot
    Write Line To Uart          reset    waitForEcho=false
    Wait For Line On Uart       resetting
    Wait For Line On Uart       quadrotor-fw .* \\(flight\\)    treatAsRegex=true
    Wait For Line On Uart       rtos: FreeRTOS
