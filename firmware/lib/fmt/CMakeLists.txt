# Heap-free printf-style formatting. Cross-compiled into the firmware and built on the
# host (from the root CMakeLists) for the unit tests, which compare it against libc.
add_library(qr_fmt STATIC qr_fmt.c)
target_include_directories(qr_fmt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(qr_fmt PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(qr_fmt PRIVATE
  -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Wconversion
  $<$<BOOL:${QR_WERROR}>:-Werror>)

if(NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(qr_fmt_tests test/test_qr_fmt.cpp)
  target_link_libraries(qr_fmt_tests PRIVATE qr_fmt GTest::gtest_main)
  gtest_discover_tests(qr_fmt_tests)
endif()
