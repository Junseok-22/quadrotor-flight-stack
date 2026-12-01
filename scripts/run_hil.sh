#!/usr/bin/env bash
# Hardware-in-the-loop run: the flight firmware in Renode (firmware/renode/hil.resc),
# driven by the simulator (qsim_hil). Starts Renode headless, waits until its
# external-control server is up, runs qsim_hil, then checks the firmware's own view of
# the link from its console (frames received/sent, CRC and framing errors, sequence gaps,
# and whether its drivers read the sensor values the simulator fed) and stops Renode.
#
#   scripts/run_hil.sh [--build build/rel] [--fw build/fw] [--out DIR] [-- qsim_hil args...]
#   e.g. scripts/run_hil.sh -- --steps 3000 --check
#
# Exit status: qsim_hil's, or 1 if the firmware saw errors on the link.
set -uo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=$ROOT/build/rel
FW=$ROOT/build/fw
OUT=""
while [ $# -gt 0 ]; do
  case "$1" in
    --build) BUILD=$(realpath "$2"); shift 2 ;;
    --fw) FW=$(realpath "$2"); shift 2 ;;
    --out) OUT=$2; shift 2 ;;
    --) shift; break ;;
    *) break ;;
  esac
done
OUT=${OUT:-$BUILD/hil}
mkdir -p "$OUT"
OUT=$(realpath "$OUT")
ELF=$FW/app/flight/flight.elf
for f in "$ELF" "$BUILD/sim/qsim_hil"; do
  [ -f "$f" ] || { echo "run_hil: missing $f (build the firmware and the simulator first)"; exit 2; }
done

rm -f "$OUT"/renode.pid "$OUT"/renode.log "$OUT"/console.log
# -P: monitor on a TCP port, so Renode doesn't read (and exit at the end of) stdin.
renode --disable-xwt -P 3458 --pid-file "$OUT/renode.pid" \
  -e "\$elf=@$ELF; include @$ROOT/firmware/renode/hil.resc; usart2 CreateFileBackend @$OUT/console.log true" \
  </dev/null >"$OUT/renode.log" 2>&1 &
stop_renode() { [ -f "$OUT/renode.pid" ] && kill "$(cat "$OUT/renode.pid")" 2>/dev/null; }
trap stop_renode EXIT

# Wait for the log line rather than probing the port: the server takes one connection.
for _ in $(seq 1 120); do
  grep -q "Listening for connections on port: 3456" "$OUT/renode.log" 2>/dev/null && break
  sleep 0.5
done
grep -q "Listening for connections on port: 3456" "$OUT/renode.log" || {
  echo "run_hil: Renode did not start; its log:"; tail -20 "$OUT/renode.log"; exit 2; }

"$BUILD/sim/qsim_hil" "$@" | tee "$OUT/qsim_hil.txt"
status=${PIPESTATUS[0]}

# The firmware prints its side of the link once a second of virtual time.
line=$(grep -a "^bridge " "$OUT/console.log" | tail -1)
echo "firmware: ${line:-no bridge report (run shorter than 1 s?)}"
if [ -n "$line" ] && ! echo "$line" | grep -q "crc errors 0 bad 0 overflows 0 gaps 0 dropped 0/0 B  uart overruns 0"; then
  echo "run_hil: the firmware saw errors on the link"
  status=1
fi
# With the emulated sensors fed, the firmware compares what its drivers read with the
# frames' copies: the gyro may be one IMU sample behind (sample and hold at 1666 Hz), so it
# must stay within the largest step-to-step change plus a 0.07 dps LSB; with noise-free
# sensors, barometer altitude within 5 cm of the true altitude change (the noisy barometer
# model drifts by design).
sensors=$(grep -a "^hil sensors" "$OUT/console.log" | tail -1)
alt_limit=0.05
grep -q "sensor noise on" "$OUT/qsim_hil.txt" && alt_limit=1e9
if [ -n "$sensors" ]; then
  echo "firmware: $sensors"
  if ! echo "$sensors" | awk -v alt_limit="$alt_limit" '{
        for (i = 1; i <= NF; ++i) {
          if ($i == "frame" && $(i+1) == "max") diff = $(i+2)
          if ($i == "(largest" && $(i+1) == "step") step = $(i+2)
          if ($i == "truth" && $(i+1) == "max") alt = $(i+2)
        }
        exit !(diff <= step + 0.075 && alt < alt_limit) }'; then
    echo "run_hil: the firmware's sensor readings don't match what the simulator fed"
    status=1
  fi
fi
exit $status
