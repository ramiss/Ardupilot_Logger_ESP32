#!/usr/bin/env bash
# End-to-end test: real ArduPlane SITL <-> host build of the logger firmware.
#
#   SITL SERIAL4 (tcp:5765)  <---->  logger_sim --connect 127.0.0.1:5765
#   (SITL keeps its simulated GPS on SERIAL3, so the logger port is SERIAL4 here)
#   SITL SERIAL0 (tcp:5760)  <---->  sitl_flight.py (arms, takes off, disarms x2)
#
# Usage (Linux / WSL), from the repository root:
#   ARDUPILOT=~/ardupilot PYTHON=~/venv/bin/python harness/sitl/run_sitl_e2e.sh [OUTDIR]
#
# ArduPilot must be built for SITL first:  ./waf configure --board sitl && ./waf plane
# The python environment needs pymavlink.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
ARDUPILOT="${ARDUPILOT:-$HOME/ardupilot}"
PYTHON="${PYTHON:-python3}"
OUT="${1:-$REPO/sitl_out}"
FLIGHTS="${FLIGHTS:-2}"
FLIGHT_TIME="${FLIGHT_TIME:-60}"

mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
rm -rf "$OUT/sitl_run" "$OUT/logger_sd"
mkdir -p "$OUT/sitl_run" "$OUT/logger_sd"

echo "== building logger_sim (host build of the firmware core)"
g++ -std=gnu++17 -O2 -Wall -pthread \
    -I"$REPO/lib/mavlink_c/src" -I"$REPO/lib/logger_core/src" \
    "$REPO/src/host/sim_main.cpp" "$REPO"/lib/logger_core/src/*.cpp \
    -o "$OUT/logger_sim"

cleanup() {
    [[ -n "${SITL_PID:-}" ]] && kill "$SITL_PID" 2>/dev/null || true
    [[ -n "${LOGGER_PID:-}" ]] && kill "$LOGGER_PID" 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup EXIT

echo "== starting ArduPlane SITL"
(cd "$OUT/sitl_run" && exec "$ARDUPILOT/build/sitl/bin/arduplane" \
    --model plane --speedup 1 -I0 \
    --defaults "$ARDUPILOT/Tools/autotest/models/plane.parm,$REPO/harness/sitl/logger_test.parm" \
    --serial4 tcp:5765 > "$OUT/sitl.log" 2>&1) &
SITL_PID=$!
sleep 3

echo "== starting logger_sim on SITL SERIAL4"
"$OUT/logger_sim" --connect 127.0.0.1:5765 --sd "$OUT/logger_sd" --status-every 10 > "$OUT/logger.log" 2>&1 &
LOGGER_PID=$!

echo "== flying ($FLIGHTS flights x ${FLIGHT_TIME}s)"
"$PYTHON" "$REPO/harness/sitl/sitl_flight.py" --connect tcp:127.0.0.1:5760 \
    --flights "$FLIGHTS" --flight-time "$FLIGHT_TIME"

sleep 2
kill "$LOGGER_PID" 2>/dev/null || true
wait "$LOGGER_PID" 2>/dev/null || true
LOGGER_PID=
kill "$SITL_PID" 2>/dev/null || true
wait "$SITL_PID" 2>/dev/null || true
SITL_PID=

echo "== logger output"
grep -E "session|SD:|STOP|START|orphan|reboot|GPS" "$OUT/logger.log" | tail -30 || true
tail -1 "$OUT/logger.log"
ls -l "$OUT/logger_sd/LOGS" "$OUT/sitl_run/logs" 2>/dev/null || true

echo "== verifying recorded logs"
"$PYTHON" "$REPO/harness/verify_logs.py" --compare-dir "$OUT/sitl_run/logs" "$OUT/logger_sd/LOGS"
