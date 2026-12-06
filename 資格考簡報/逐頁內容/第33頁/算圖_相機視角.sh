#!/usr/bin/env bash
# 第 33 頁代表案例（論文 4.5.3 節，格局一有行人、移動中操作、完整任務 343.8 s）之手腕相機與機身相機重播算圖。
# 12/07 Howard「感覺還是要有動態障礙物的版本 然後 希望還加上鏡頭跟遮罩辨識畫面」。實驗當時未存影像 ⇒ 依狀態紀錄逐格擺位後重新算圖，不是物理重跑、不跑控制。
# 時間格點與跟車視角影格相同（--every 16、--t-from 32.26），兩支影片可逐格對齊。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
DIR="${GUARD_RUNS_DIR:?}/$RUN_ID"
FRAMES="${VIDEO_FRAMES:?}"
cd "$WS"
test ! -e "$FRAMES"
export M8_SCENE_REG=20261121_m8_house_r2w3_scene.json
export REPLAY_VIEWS=wrist,base
"/home/howardchen/venvs/isaacsim-6.0.1/bin/python" -u "$HERE/重播_相機視角.py" \
  --run m8house_d2_unified_321 --reg evaluation/experiments/20261121_m8_house_r2w3_scene.json \
  --out "$FRAMES" --every 16 --t-from 32.26 --headless --recorded-drawer-pose --exit-after-save \
  > "$DIR/render.log" 2>&1 &
render_pid=$!
echo "起 sim PID=$render_pid" > "$DIR/run.log"
trap 'kill -TERM "$render_pid" 2>/dev/null || true' EXIT
wait "$render_pid"
trap - EXIT
test -s "$FRAMES/replay_meta.json"
