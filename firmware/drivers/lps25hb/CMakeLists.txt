# LPS25HB barometer driver. Portable C: cross-compiled into the firmware and unit-tested
# on the host against a fake I2C device.
add_library(drv_lps25hb STATIC lps25hb.c)
target_include_directories(drv_lps25hb PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(drv_lps25hb PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(drv_lps25hb PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)
target_link_libraries(drv_lps25hb PUBLIC m)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(lps25hb_tests test/test_lps25hb.cpp)
  target_link_libraries(lps25hb_tests PRIVATE drv_lps25hb GTest::gtest_main)
  gtest_discover_tests(lps25hb_tests)
endif()
