# State estimation library: plain C, no heap, single precision, like control/. Built for
# the host (sim + unit tests) and cross-compiled for the STM32F4 from firmware/.
add_library(qr_ekf STATIC src/qr_ekf.c)
target_include_directories(qr_ekf PUBLIC include)
set_target_properties(qr_ekf PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(qr_ekf PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion
  $<$<BOOL:${QR_WERROR}>:-Werror>
  # On the MCU the firmware builds for size (-Os); the filter runs at 1 kHz, so speed.
  $<$<BOOL:${CMAKE_CROSSCOMPILING}>:-O2>)
target_link_libraries(qr_ekf PUBLIC qr_ctrl m)  # qr_math: rotation helpers

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(qr_ekf_tests test/test_qr_ekf.cpp)
  target_link_libraries(qr_ekf_tests PRIVATE qr_ekf GTest::gtest_main)
  gtest_discover_tests(qr_ekf_tests)
endif()
