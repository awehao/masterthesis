#!/usr/bin/env bash
# 第 33 頁代表案例（論文 4.5.3 節，格局一有行人、移動中操作、完整任務 343.8 s）之 Isaac 重播算圖。
# 12/07 晚改版後保留：此為第 321 趟（格局一有行人）跟車／俯視影格的實際算圖參數（當時檔名 算圖_代表案例.sh，由 啟動代表案例算圖.sh 啟動）；產生辨識重播影片.py walkers 用其跟車影格。
# 依既有狀態紀錄逐格擺位算圖，不是物理重跑、不跑控制；參數比照 第八次進度報告素材/產生程式/render_w1_restricted_follow_241.sh。
set -euo pipefail
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
DIR="${GUARD_RUNS_DIR:?}/$RUN_ID"
FRAMES="${VIDEO_FRAMES:?}"
cd "$WS"
test ! -e "$FRAMES"
export M8_SCENE_REG=20261121_m8_house_r2w3_scene.json
export REPLAY_VIEWS=follow,top
export REPLAY_FOLLOW_SIGMA=4.0
"/home/howardchen/venvs/isaacsim-6.0.1/bin/python" -u evaluation/isaac_m8_house_d2_replay.py \
  --run m8house_d2_unified_321 --reg evaluation/experiments/20261121_m8_house_r2w3_scene.json \
  --out "$FRAMES" --every 16 --t-from 32.26 --headless --recorded-drawer-pose --exit-after-save \
  > "$DIR/render.log" 2>&1 &
render_pid=$!
echo "起 sim PID=$render_pid" > "$DIR/run.log"
trap 'kill -TERM "$render_pid" 2>/dev/null || true' EXIT
wait "$render_pid"
trap - EXIT
test -s "$FRAMES/replay_meta.json"
