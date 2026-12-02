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
add_library(qsim_loop src/closed_loop.cpp src/ekf_params.cpp src/trajectory.cpp src/scenario.cpp src/min_snap.cpp)
target_link_libraries(qsim_loop PUBLIC qsim qr_ctrl qr_ekf PRIVATE qr_warnings)

# Estimation: the C error-state EKF (estimation/) against the simulator's sensors.
add_library(qsim_est src/ekf_drift.cpp src/ekf_run.cpp src/ekf_flight.cpp src/failures.cpp)
target_link_libraries(qsim_est PUBLIC qsim_loop PRIVATE qr_warnings)

add_executable(qsim_ekf_drift apps/qsim_ekf_drift.cpp)
target_link_libraries(qsim_ekf_drift PRIVATE qsim_est qr_warnings)

add_executable(qsim_failures apps/qsim_failures.cpp)
target_link_libraries(qsim_failures PRIVATE qsim_est qr_warnings)

add_executable(qsim_min_snap apps/qsim_min_snap.cpp)
target_link_libraries(qsim_min_snap PRIVATE qsim_loop qr_warnings)

add_executable(qsim_ekf_flight apps/qsim_ekf_flight.cpp)
target_link_libraries(qsim_ekf_flight PRIVATE qsim_est qr_warnings)

add_executable(qsim_ekf_run apps/qsim_ekf_run.cpp)
target_link_libraries(qsim_ekf_run PRIVATE qsim_est qr_warnings)

add_executable(qsim_closed_loop apps/qsim_closed_loop.cpp)
target_link_libraries(qsim_closed_loop PRIVATE qsim_loop qr_warnings)

add_executable(qsim_track apps/qsim_track.cpp)
target_link_libraries(qsim_track PRIVATE qsim_loop qr_warnings)

# Renode's external-control client (MIT, vendored from Renode 1.17.1 so it matches the
# server's protocol): advances the emulation's virtual time for hardware-in-the-loop runs.
find_package(Threads REQUIRED)
add_library(renode_api STATIC third_party/renode_api/lib/renode_api.c third_party/renode_api/lib/connection.c)
target_include_directories(renode_api SYSTEM PUBLIC third_party/renode_api/include)
target_compile_options(renode_api PRIVATE -fno-strict-aliasing -w)
target_link_libraries(renode_api PRIVATE Threads::Threads)

# Telemetry to the ground station (ros2_ws/src/qr_ground), UDP.
add_library(qsim_telem src/telemetry_udp.cpp)
target_include_directories(qsim_telem PUBLIC include)
target_link_libraries(qsim_telem PUBLIC bridge_proto PRIVATE qr_warnings)

add_executable(qsim_telemetry apps/qsim_telemetry.cpp)
target_link_libraries(qsim_telemetry PRIVATE qsim_loop qsim_telem qr_warnings)

add_library(qsim_hil_link src/renode_link.cpp)
target_link_libraries(qsim_hil_link PUBLIC qsim bridge_proto PRIVATE renode_api qr_warnings)

add_executable(qsim_hil apps/qsim_hil.cpp)
target_link_libraries(qsim_hil PRIVATE qsim qsim_loop qsim_hil_link qsim_telem qr_warnings)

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
  test/test_scenarios.cpp
  test/test_ekf_propagation.cpp
  test/test_ekf_updates.cpp
  test/test_ekf_flight.cpp
  test/test_min_snap.cpp
  test/test_failures.cpp)
target_link_libraries(qsim_tests PRIVATE qsim qsim_loop qsim_est GTest::gtest_main qr_warnings)
target_compile_definitions(qsim_tests PRIVATE QR_REPO_DIR="${PROJECT_SOURCE_DIR}")
# NO_PRETTY_VALUES: keep the scenario names in CTest instead of the parameter index.
gtest_discover_tests(qsim_tests NO_PRETTY_VALUES)
