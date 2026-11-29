cmake_minimum_required(VERSION 3.20)
project(hello_fw C)

add_executable(hello_fw.elf main.c)
target_compile_options(hello_fw.elf PRIVATE -O1 -g -Wall -Wextra)
target_link_options(hello_fw.elf PRIVATE
  -T${CMAKE_CURRENT_SOURCE_DIR}/stm32f407.ld -nostartfiles -Wl,-Map=hello_fw.map)
