add_executable(flight main.c flight_loops.c cli.c bridge.c estimator.c)
target_link_libraries(flight PRIVATE fw_rtos freertos_kernel loop_stats drv_lsm6dso drv_lps25hb bridge_proto qr_ctrl qr_ekf fw_warnings)
target_compile_definitions(flight PRIVATE FW_VERSION="${QR_FW_VERSION}")
qr_add_firmware(flight)
