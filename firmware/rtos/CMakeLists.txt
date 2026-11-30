# FreeRTOS kernel (third_party/FreeRTOS-Kernel, a submodule) built with our config.
# Kernel sources keep their own warnings policy; our flags apply to our code only.
set(FREERTOS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/FreeRTOS-Kernel)
if(NOT EXISTS ${FREERTOS_DIR}/tasks.c)
  message(FATAL_ERROR "FreeRTOS kernel missing: run `git submodule update --init`")
endif()

add_library(freertos_kernel STATIC
  ${FREERTOS_DIR}/tasks.c
  ${FREERTOS_DIR}/queue.c
  ${FREERTOS_DIR}/list.c
  ${FREERTOS_DIR}/portable/GCC/ARM_CM4F/port.c)
target_include_directories(freertos_kernel PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${FREERTOS_DIR}/include
  ${FREERTOS_DIR}/portable/GCC/ARM_CM4F)

# Hooks the kernel calls (OBJECT so they always link).
add_library(fw_rtos OBJECT rtos_hooks.c)
target_link_libraries(fw_rtos PUBLIC freertos_kernel fw_sys PRIVATE fw_warnings)
