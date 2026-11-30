# SPSC byte ring (console TX queue). Portable C: cross-compiled into the firmware and
# unit-tested on the host.
add_library(ringbuf STATIC ringbuf.c)
target_include_directories(ringbuf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(ringbuf PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(ringbuf PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion $<$<BOOL:${QR_WERROR}>:-Werror>)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  include(GoogleTest)
  add_executable(ringbuf_tests test/test_ringbuf.cpp)
  target_link_libraries(ringbuf_tests PRIVATE ringbuf GTest::gtest_main Threads::Threads)
  gtest_discover_tests(ringbuf_tests)
endif()
