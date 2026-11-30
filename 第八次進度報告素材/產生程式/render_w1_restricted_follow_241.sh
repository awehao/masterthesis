#!/usr/bin/env bash
# Only render the recorded W1 run, under the shared Isaac/thermal guard.
set -euo pipefail
WS="$(cd "$(dirname "$0")/../.." && pwd)"
DIR="${GUARD_RUNS_DIR:?}/$RUN_ID"
FRAMES="${VIDEO_FRAMES:?}"
cd "$WS"
test ! -e "$FRAMES"
export M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json
export REPLAY_VIEWS=follow
export REPLAY_FOLLOW_SIGMA=4.0
"/home/howardchen/venvs/isaacsim-6.0.1/bin/python" -u evaluation/isaac_m8_house_d2_replay.py \
  --run m8house_d2_unified_241 --reg evaluation/experiments/20261128_m8_house_r2w3c_scene.json \
  --out "$FRAMES" --every 16 --t-from 34.96 --headless --recorded-drawer-pose --exit-after-save \
  > "$DIR/render.log" 2>&1 &
render_pid=$!
echo "起 sim PID=$render_pid" > "$DIR/run.log"
trap 'kill -TERM "$render_pid" 2>/dev/null || true' EXIT
wait "$render_pid"
trap - EXIT
test -s "$FRAMES/replay_meta.json"
