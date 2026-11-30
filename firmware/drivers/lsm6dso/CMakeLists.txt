# LSM6DSO IMU driver. Portable C: cross-compiled into the firmware and unit-tested on the
# host against a fake SPI device.
add_library(drv_lsm6dso STATIC lsm6dso.c)
target_include_directories(drv_lsm6dso PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(drv_lsm6dso PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(drv_lsm6dso PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(lsm6dso_tests test/test_lsm6dso.cpp)
  target_link_libraries(lsm6dso_tests PRIVATE drv_lsm6dso GTest::gtest_main)
  gtest_discover_tests(lsm6dso_tests)
endif()
