find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)
include(GoogleTest)

add_library(qsim src/rigid_body.cpp)
target_include_directories(qsim PUBLIC include)
target_link_libraries(qsim PUBLIC Eigen3::Eigen PRIVATE qr_warnings)

add_executable(qsim_tests
  test/test_quat.cpp
  test/test_rk4.cpp
  test/test_rigid_body.cpp)
target_link_libraries(qsim_tests PRIVATE qsim GTest::gtest_main qr_warnings)
gtest_discover_tests(qsim_tests)
