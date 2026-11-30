# Chip and board support. OBJECT libraries, not static archives: strong definitions that
# override weak ones (SysTick_Handler, bsp_fault_handler) would otherwise be left in the
# archive, since the weak default already satisfies the linker.
add_library(bsp_stm32f407 OBJECT startup.c clock.c gpio.c uart.c serial.c spi.c i2c.c systime.c board.c)
target_include_directories(bsp_stm32f407 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(bsp_stm32f407 PUBLIC ringbuf PRIVATE fw_warnings)
target_link_options(bsp_stm32f407 INTERFACE
  -T${CMAKE_CURRENT_SOURCE_DIR}/stm32f407.ld -nostartfiles)

# The 1 kHz SysTick for bare-metal apps (an RTOS brings its own).
add_library(bsp_systick OBJECT systick.c)
target_link_libraries(bsp_systick PUBLIC bsp_stm32f407 PRIVATE fw_warnings)
