find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)
include(GoogleTest)

add_library(qsim
  src/rigid_body.cpp
  src/quadrotor.cpp
  src/csv_logger.cpp
  src/sensors.cpp
  src/wind.cpp)
target_include_directories(qsim PUBLIC include)
target_link_libraries(qsim PUBLIC Eigen3::Eigen PRIVATE qr_warnings)

# Sim + C flight controller in the loop.
add_library(qsim_loop src/closed_loop.cpp src/trajectory.cpp src/scenario.cpp)
target_link_libraries(qsim_loop PUBLIC qsim qr_ctrl PRIVATE qr_warnings)

add_executable(qsim_closed_loop apps/qsim_closed_loop.cpp)
target_link_libraries(qsim_closed_loop PRIVATE qsim_loop qr_warnings)

add_executable(qsim_track apps/qsim_track.cpp)
target_link_libraries(qsim_track PRIVATE qsim_loop qr_warnings)

add_executable(qsim_scenarios apps/qsim_scenarios.cpp)
target_link_libraries(qsim_scenarios PRIVATE qsim_loop qr_warnings)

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
  test/test_design_params.cpp
  test/test_closed_loop.cpp
  test/test_position.cpp
  test/test_wind.cpp
  test/test_scenarios.cpp)
target_link_libraries(qsim_tests PRIVATE qsim qsim_loop GTest::gtest_main qr_warnings)
target_compile_definitions(qsim_tests PRIVATE QR_REPO_DIR="${PROJECT_SOURCE_DIR}")
# NO_PRETTY_VALUES: keep the scenario names in CTest instead of the parameter index.
gtest_discover_tests(qsim_tests NO_PRETTY_VALUES)
