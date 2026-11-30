add_executable(blinky main.c)
target_link_libraries(blinky PRIVATE bsp_systick fw_sys fw_warnings)
target_compile_definitions(blinky PRIVATE FW_VERSION="${QR_FW_VERSION}")
qr_add_firmware(blinky)
