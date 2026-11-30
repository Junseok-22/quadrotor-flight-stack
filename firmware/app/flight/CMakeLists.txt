add_executable(flight main.c flight_loops.c)
target_link_libraries(flight PRIVATE fw_rtos freertos_kernel loop_stats drv_lsm6dso qr_ctrl fw_warnings)
target_compile_definitions(flight PRIVATE FW_VERSION="${QR_FW_VERSION}")
qr_add_firmware(flight)
