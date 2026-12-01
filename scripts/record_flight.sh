#!/usr/bin/env bash
# Record a flight through the ground station: starts it (telemetry node, foxglove_bridge,
# rosbag MCAP recording), runs a telemetry source, and stops it all cleanly.
#   scripts/record_flight.sh OUT_BAG [--build DIR] [--sim [qsim_telemetry args]]
#   scripts/record_flight.sh OUT_BAG [--build DIR] --hil [qsim_hil args]
# --sim (default) flies the estimated figure-8 in the simulator at real time; --hil flies
# the firmware in Renode (scripts/run_hil.sh) and forwards its telemetry. Foxglove can
# watch live at ws://localhost:8765 meanwhile.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=$(realpath -m "$1"); shift
BUILD=$ROOT/build
MODE=sim
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --build) BUILD=$(realpath "$2"); shift 2 ;;
    --sim) MODE=sim; shift ;;
    --hil) MODE=hil; shift ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
set +u
source /opt/ros/*/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
rm -rf "$OUT"
LOG=$(mktemp -d)
setsid ros2 launch qr_ground ground_station.launch.py record:=true bag:="$OUT" > "$LOG/ground.log" 2>&1 &
GS=$!
# The recorder first, with SIGTERM: it then flushes and closes the bag (here it ignores the
# SIGINT launch relays), and only then the nodes.
stop() {
  local rec
  rec=$(pgrep -g "$GS" -f "ros2 bag record" || true)
  if [ -n "$rec" ]; then
    kill -TERM $rec 2>/dev/null || true
    for _ in $(seq 1 30); do kill -0 $rec 2>/dev/null || break; sleep 0.5; done
  fi
  kill -INT -- -"$GS" 2>/dev/null || true
  wait "$GS" 2>/dev/null || true
}
trap stop EXIT
sleep 4  # nodes up, recorder subscribed
if [ "$MODE" = sim ]; then
  "$BUILD/sim/qsim_telemetry" "${ARGS[@]}"
else
  "$ROOT/scripts/run_hil.sh" --build "$BUILD" -- --telemetry 127.0.0.1:14560 "${ARGS[@]}"
fi
sleep 1
stop
trap - EXIT
ros2 bag info "$OUT" | grep -E "Duration|Messages"
