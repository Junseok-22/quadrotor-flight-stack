find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)
include(GoogleTest)

add_library(qsim
  src/rigid_body.cpp
  src/quadrotor.cpp
  src/csv_logger.cpp
  src/sensors.cpp)
target_include_directories(qsim PUBLIC include)
target_link_libraries(qsim PUBLIC Eigen3::Eigen PRIVATE qr_warnings)

add_executable(qsim_run apps/qsim_run.cpp)
target_link_libraries(qsim_run PRIVATE qsim qr_warnings)

add_executable(qsim_sensors apps/qsim_sensors.cpp)
target_link_libraries(qsim_sensors PRIVATE qsim qr_warnings)

add_executable(qsim_tests
  test/test_quat.cpp
  test/test_rk4.cpp
  test/test_rigid_body.cpp
  test/test_quadrotor.cpp
  test/test_sensors.cpp
  test/test_design_params.cpp)
target_link_libraries(qsim_tests PRIVATE qsim GTest::gtest_main qr_warnings)
target_include_directories(qsim_tests PRIVATE ${PROJECT_SOURCE_DIR}/control/include)
gtest_discover_tests(qsim_tests)
