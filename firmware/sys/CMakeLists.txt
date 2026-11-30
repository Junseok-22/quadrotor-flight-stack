# System services on top of the BSP: console, fault reporting. OBJECT library so the
# strong bsp_fault_handler here always replaces the BSP's weak default.
add_library(fw_sys OBJECT console.c fault.c)
target_include_directories(fw_sys PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fw_sys PUBLIC bsp_stm32f407 qr_fmt PRIVATE fw_warnings)
