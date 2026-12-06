#!/usr/bin/env bash
# 第 33 頁代表案例之 Isaac 重播算圖。12/07 晚 Howard「33代表案例我想放受限空間的」⇒ 改為受限空間、移動中操作、第 1 組物件位置（＝論文圖 4.5 同一筆，完整任務 325.1 s）；
# 原格局一有行人版（第 321 趟、r2w3 場景、t-from 32.26）見 git 歷史與 舊版/。
# 依既有狀態紀錄逐格擺位算圖，不是物理重跑、不跑控制；參數比照 第八次進度報告素材/產生程式/render_w1_restricted_follow_241.sh。
set -euo pipefail
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
DIR="${GUARD_RUNS_DIR:?}/$RUN_ID"
FRAMES="${VIDEO_FRAMES:?}"
cd "$WS"
test ! -e "$FRAMES"
export M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json
export REPLAY_VIEWS=follow,top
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
