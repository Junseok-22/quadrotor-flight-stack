cmake_minimum_required(VERSION 3.20)
project(quadrotor LANGUAGES C CXX)

option(QR_WERROR "Treat warnings as errors" OFF)
option(QR_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# An active conda env would otherwise shadow system Eigen/GTest via PATH.
if(DEFINED ENV{CONDA_PREFIX})
  list(APPEND CMAKE_IGNORE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Warning flags applied to our own targets only (not third-party headers).
add_library(qr_warnings INTERFACE)
target_compile_options(qr_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow $<$<BOOL:${QR_WERROR}>:-Werror>)

if(QR_SANITIZE)
  # -O1 as the ASan docs recommend: Eigen at -O0 under ASan is ~500x slower than Release,
  # which makes the closed-loop scenario tests take minutes. Asserts stay on in Debug.
  add_compile_options(-O1 -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

enable_testing()
add_subdirectory(control)
add_subdirectory(estimation)
add_subdirectory(firmware/lib/fmt)        # host builds of portable firmware libraries,
add_subdirectory(firmware/lib/loopstats)  # for their unit tests
add_subdirectory(firmware/lib/ringbuf)
add_subdirectory(firmware/lib/bridge)
add_subdirectory(firmware/drivers/lsm6dso)
add_subdirectory(firmware/drivers/lps25hb)
add_subdirectory(sim)
