# Loop timing statistics (jitter, latency, execution time). Portable C: cross-compiled
# into the firmware and unit-tested on the host.
add_library(loop_stats STATIC loop_stats.c)
target_include_directories(loop_stats PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(loop_stats PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(loop_stats PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)
target_link_libraries(loop_stats PUBLIC m)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(loop_stats_tests test/test_loop_stats.cpp)
  target_link_libraries(loop_stats_tests PRIVATE loop_stats GTest::gtest_main)
  gtest_discover_tests(loop_stats_tests)
endif()
