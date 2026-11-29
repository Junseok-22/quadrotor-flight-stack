# Cross build for the STM32F4 (Cortex-M4F):
#   cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/cmake/arm-none-eabi.cmake
cmake_minimum_required(VERSION 3.20)
project(quadrotor_firmware C ASM)

option(QR_WERROR "Treat warnings as errors" OFF)

add_subdirectory(hello)

# Flight control library, the same sources the sim runs.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../control ${CMAKE_CURRENT_BINARY_DIR}/control)
