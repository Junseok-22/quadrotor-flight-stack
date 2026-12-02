# Flight control library: plain C, no heap, single precision. Built for the host
# (sim + unit tests) and cross-compiled for the STM32F4 from firmware/.
add_library(qr_ctrl STATIC
  src/qr_ctrl.c
  src/qr_math.c
  src/qr_pos.c
  src/qr_geom.c
  src/qr_traj.c
  src/qr_fdi.c)
target_include_directories(qr_ctrl PUBLIC include)
set_target_properties(qr_ctrl PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
# -Wdouble-promotion / -Wfloat-conversion: on a Cortex-M4F any double math is
# software-emulated, so implicit float<->double conversions are bugs here.
target_compile_options(qr_ctrl PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)
target_link_libraries(qr_ctrl PUBLIC m)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(qr_ctrl_tests test/test_qr_ctrl.cpp test/test_qr_pos_geom.cpp)
  target_link_libraries(qr_ctrl_tests PRIVATE qr_ctrl GTest::gtest_main)
  gtest_discover_tests(qr_ctrl_tests)
endif()
