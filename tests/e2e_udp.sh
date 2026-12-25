#!/usr/bin/env bash
# End-to-end check over real UDP sockets: mavsim <-> mavgcs flies a mission,
# records it, and the recording replays with the same frame count.
set -euo pipefail

BIN_DIR="$1"
SRC_DIR="$2"
WORK="$(mktemp -d)"
trap 'kill "${SIM_PID:-0}" 2>/dev/null || true; rm -rf "$WORK"' EXIT

GCS_PORT=14650
SIM_PORT=14680

"$BIN_DIR/mavsim" --port "$SIM_PORT" --target "127.0.0.1:$GCS_PORT" --speed 10 --duration 120 \
  >"$WORK/sim.log" 2>&1 &
SIM_PID=$!

"$BIN_DIR/mavgcs" --ui log --port "$GCS_PORT" --duration 50 \
  --script "params-save:$WORK/saved.params,param-get:MIS_TAKEOFF_ALT,param-set:MIS_TAKEOFF_ALT=12,params-diff:$WORK/saved.params" \
  >"$WORK/gcs-diff.log" 2>&1 || true
grep -q "parameters saved" "$WORK/gcs-diff.log"
grep -q "parameter MIS_TAKEOFF_ALT = 10" "$WORK/gcs-diff.log"
grep -q "parameters differ" "$WORK/gcs-diff.log"

"$BIN_DIR/mavgcs" --ui log --port "$GCS_PORT" --record "$WORK/run.tlog" --duration 40 \
  --script "params-load:$WORK/saved.params,params-diff:$WORK/saved.params,mission:$SRC_DIR/examples/mission_square.txt,verify:$SRC_DIR/examples/mission_square.txt,download:$WORK/readback.txt,arm,start,wait-disarmed" \
  >"$WORK/gcs.log" 2>&1

grep -q "parameters match" "$WORK/gcs.log"
grep -q "mission uploaded: 6 items" "$WORK/gcs.log"
grep -q "mission verified: 6 items match" "$WORK/gcs.log"
[ "$(wc -l <"$WORK/readback.txt")" -eq 6 ]
grep -q "vehicle disarmed" "$WORK/gcs.log"
grep -q "Landed, disarmed" "$WORK/sim.log"

kill "$SIM_PID" 2>/dev/null || true
wait "$SIM_PID" 2>/dev/null || true

"$BIN_DIR/mavsim" --port "$SIM_PORT" --target "127.0.0.1:$GCS_PORT" --speed 8 --loss 0.2 --seed 3 --duration 40 \
  >"$WORK/sim-loss.log" 2>&1 &
SIM_PID=$!

"$BIN_DIR/mavgcs" --ui log --port "$GCS_PORT" --duration 30 \
  --script "params-save:$WORK/loss.params,param-get:BAT_N_CELLS,param-set:BAT_N_CELLS=6,param-get:BAT_N_CELLS" \
  >"$WORK/gcs-loss.log" 2>&1

grep -q "parameters saved" "$WORK/gcs-loss.log"
grep -q "parameter BAT_N_CELLS = 6" "$WORK/gcs-loss.log"

LIVE_FRAMES="$(sed -n 's/^summary: \([0-9]*\) frames.*/\1/p' "$WORK/gcs.log")"

"$BIN_DIR/mavgcs" --ui log --replay "$WORK/run.tlog" --speed 100 >"$WORK/replay.log" 2>&1
REPLAY_FRAMES="$(sed -n 's/^summary: \([0-9]*\) frames.*/\1/p' "$WORK/replay.log")"

[ "$LIVE_FRAMES" = "$REPLAY_FRAMES" ] || {
  echo "frame count mismatch: live=$LIVE_FRAMES replay=$REPLAY_FRAMES" >&2
  exit 1
}
echo "e2e ok: $LIVE_FRAMES frames recorded and replayed, parameters saved and loaded"
