#!/usr/bin/env bash
# Environment check: a hello-world builds and runs in each toolchain.
# Usage: bash scripts/check_env.sh
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=$ROOT/build/day0
PASS=0; FAIL=0
ok()   { echo "  [PASS] $1"; PASS=$((PASS+1)); }
bad()  { echo "  [FAIL] $1"; FAIL=$((FAIL+1)); }
step() { echo; echo "== $1"; }

step "Host C++ (CMake + Eigen + GTest)"
if cmake -S "$ROOT" -B "$BUILD/host" -G Ninja -DCMAKE_BUILD_TYPE=Release >/dev/null &&
   cmake --build "$BUILD/host" >/dev/null &&
   ctest --test-dir "$BUILD/host" --output-on-failure >/dev/null; then ok "host build + gtest"; else bad "host build + gtest"; fi

step "ARM cross toolchain (arm-none-eabi-gcc)"
rm -rf "$BUILD/fw"  # fresh: a stale cache from another source dir would break configure
if cmake -S "$ROOT/firmware" -B "$BUILD/fw" -G Ninja \
     -DCMAKE_TOOLCHAIN_FILE="$ROOT/firmware/cmake/arm-none-eabi.cmake" >/dev/null &&
   cmake --build "$BUILD/fw" >/dev/null; then
  "$ROOT/scripts/check_embedded.sh" "$BUILD/fw/control/libqr_ctrl.a" &&
    "$ROOT/scripts/check_embedded.sh" --allow-float-promotion "$BUILD/fw/app/blinky/blinky.elf" &&
    ok "firmware ELF + control lib built"
else bad "firmware ELF built"; fi

step "Renode (boot blinky.elf on the STM32F407 board, read UART)"
if command -v renode >/dev/null && [ -f "$BUILD/fw/app/blinky/blinky.elf" ]; then
  rm -f "$BUILD/uart.log"
  OUT=$(timeout 90 renode --disable-xwt --console -e \
    "mach create; machine LoadPlatformDescription @$ROOT/firmware/renode/quadrotor_f4.repl; sysbus LoadELF @$BUILD/fw/app/blinky/blinky.elf; sysbus.usart2 CreateFileBackend @$BUILD/uart.log true; emulation RunFor \"0.1\"; quit" </dev/null 2>&1)
  if grep -q "quadrotor-fw" "$BUILD/uart.log" 2>/dev/null; then ok "Renode UART output"; else echo "$OUT" | tail -15; bad "Renode UART output"; fi
else bad "Renode missing or ELF not built"; fi

step "Python (numpy + matplotlib)"
if /usr/bin/python3 "$ROOT/scripts/hello_plot.py" "$BUILD/hello_plot.png"; then ok "plot -> $BUILD/hello_plot.png"; else bad "python plot"; fi

step "ROS 2 (colcon build + run node)"
ROS_SETUP=$(ls /opt/ros/*/setup.bash 2>/dev/null | head -1)
if [ -n "$ROS_SETUP" ]; then
  if ( set +u; source "$ROS_SETUP"; cd "$ROOT/ros2_ws" && colcon build --symlink-install >/dev/null &&
       source install/setup.bash && timeout 10 ros2 run qr_hello hello --ros-args -p count:=1 ) ; then
    ok "ros2 node ($ROS_SETUP)"; else bad "ros2 node"; fi
else bad "ROS 2 not installed"; fi

step "Windows side (manual)"
echo "  - MATLAB: run matlab/hello_day0.m  (needs Control System Toolbox + Simulink)"
echo "  - Foxglove: install desktop app on Windows; later connect to ws://localhost:8765 (foxglove_bridge)"

echo; echo "Summary: $PASS passed, $FAIL failed"
[ $FAIL -eq 0 ]
