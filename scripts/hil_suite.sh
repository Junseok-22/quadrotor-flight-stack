#!/usr/bin/env bash
# Hardware-in-the-loop flight suite: every qsim_hil scenario through scripts/run_hil.sh
# (a fresh Renode per scenario), with a markdown results table.
#   scripts/hil_suite.sh [--build build/rel] [--fw build/fw] [--out DIR]
# Writes DIR/hil_suite.md (also appended to $GITHUB_STEP_SUMMARY when set) and
# DIR/<scenario>.csv; exits non-zero if any scenario fails.
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
ARGS=()
OUT=$ROOT/build/rel/hil
while [ $# -gt 0 ]; do
  case "$1" in
    --build|--fw) ARGS+=("$1" "$2"); [ "$1" = --build ] && OUT=$(realpath "$2")/hil; shift 2 ;;
    --out) OUT=$2; shift 2 ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
done
mkdir -p "$OUT"
SUMMARY=$OUT/hil_suite.md
cat > "$SUMMARY" <<'MD'
| Scenario | Pass | Frames answered | Late | Max error [cm] | In-process twin [cm] | Final error [cm] | HIL vs twin [cm] | Max tilt [deg] | Speed |
|---|---|---|---|---|---|---|---|---|---|
MD
status=0
for sc in hover_noisy step_2m gust rotor_fail hover_est figure8_est; do
  echo "=== $sc"
  if ! "$ROOT/scripts/run_hil.sh" "${ARGS[@]}" --out "$OUT/$sc" -- \
      --scenario "$sc" --check --log "$OUT/$sc.csv" --summary "$SUMMARY"; then
    status=1
    grep -q "^| $sc |" "$SUMMARY" || echo "| $sc | ❌ | – | – | – | – | – | – | – | – |" >> "$SUMMARY"
  fi
done
echo
cat "$SUMMARY"
[ -n "${GITHUB_STEP_SUMMARY:-}" ] && { echo "## Hardware-in-the-loop flights"; echo; cat "$SUMMARY"; } >> "$GITHUB_STEP_SUMMARY"
exit $status
