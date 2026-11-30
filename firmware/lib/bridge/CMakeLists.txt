# Simulator <-> firmware bridge protocol (COBS + CRC-16 frames). Portable C: compiled
# into the firmware and into the simulator, and unit-tested on the host.
add_library(bridge_proto STATIC bridge_proto.c)
target_include_directories(bridge_proto PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(bridge_proto PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(bridge_proto PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(bridge_proto_tests test/test_bridge_proto.cpp)
  target_link_libraries(bridge_proto_tests PRIVATE bridge_proto GTest::gtest_main)
  gtest_discover_tests(bridge_proto_tests)
endif()
