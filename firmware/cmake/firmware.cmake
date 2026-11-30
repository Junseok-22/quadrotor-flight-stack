# qr_add_firmware(target): turn an executable into a flashable image.
#   <target>.elf (with a .map), <target>.bin and <target>.hex next to it, and a
#   flash/RAM usage report at link time.
function(qr_add_firmware target)
  set_target_properties(${target} PROPERTIES SUFFIX ".elf")
  # OBJECT libraries only contribute their objects to targets that link them directly.
  target_link_libraries(${target} PRIVATE bsp_stm32f407 fw_sys)
  target_link_options(${target} PRIVATE
    -Wl,-Map=$<TARGET_FILE_DIR:${target}>/${target}.map
    -Wl,--print-memory-usage)
  add_custom_command(TARGET ${target} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
    VERBATIM)
endfunction()
