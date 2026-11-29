cmake_minimum_required(VERSION 3.20)
project(quadrotor_sim CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

add_executable(hello_sim hello_sim.cpp)
target_link_libraries(hello_sim PRIVATE Eigen3::Eigen)
target_compile_options(hello_sim PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(hello_test hello_test.cpp)
target_link_libraries(hello_test PRIVATE Eigen3::Eigen GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(hello_test)
