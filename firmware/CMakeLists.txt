# Cross build for the STM32F407 (Cortex-M4F):
#   cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
#   cmake --build build/fw          -> build/fw/app/{blinky,flight}/*.elf (+ .bin, .hex, .map)
# FreeRTOS is a submodule: git submodule update --init
cmake_minimum_required(VERSION 3.20)
project(quadrotor_firmware C ASM)

option(QR_WERROR "Treat warnings as errors" OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE MinSizeRel)
endif()
set(CMAKE_C_FLAGS_MINSIZEREL "-Os -g")  # keep symbols: the .elf is what Renode and gdb load

# Firmware version printed at boot.
execute_process(COMMAND git describe --always --dirty --tags
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  OUTPUT_VARIABLE QR_FW_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT QR_FW_VERSION)
  set(QR_FW_VERSION "unknown")
endif()

# Firmware code: double precision has to be explicit (the FPU is single precision).
add_library(fw_warnings INTERFACE)
target_compile_options(fw_warnings INTERFACE
  -Wall -Wextra -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  -Wformat=2 -Wundef -Wstrict-prototypes
  $<$<BOOL:${QR_WERROR}>:-Werror>)

include(cmake/firmware.cmake)

# Flight control library, the same sources the sim runs.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../control ${CMAKE_CURRENT_BINARY_DIR}/control)
# State estimation, likewise the sim's own sources.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../estimation ${CMAKE_CURRENT_BINARY_DIR}/estimation)

add_subdirectory(lib/fmt)
add_subdirectory(lib/loopstats)
add_subdirectory(lib/ringbuf)
add_subdirectory(lib/bridge)
add_subdirectory(drivers/lsm6dso)
add_subdirectory(drivers/lps25hb)
add_subdirectory(bsp/stm32f407)
add_subdirectory(sys)
add_subdirectory(rtos)
add_subdirectory(app/blinky)
add_subdirectory(app/flight)
