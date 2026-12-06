#!/usr/bin/env bash
# 第 33 頁代表案例二：受限空間、移動中操作、第 1 組物件位置（論文圖 4.5 同一筆，完整任務 325.1 s，無行人）之手腕相機與機身相機重播算圖。
# 12/07 Howard「感覺還是要有動態障礙物的版本 然後 希望還加上鏡頭跟遮罩辨識畫面」。實驗當時未存影像 ⇒ 依狀態紀錄逐格擺位後重新算圖，不是物理重跑、不跑控制。
# 12/07 Howard「我要受限空間 跟有動態障礙物兩者都要有辨識畫面」⇒ 兩筆代表案例都算相機視角。
# 時間格點與跟車視角影格相同（--every 16、--t-from 34.96），兩支影片可逐格對齊。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
DIR="${GUARD_RUNS_DIR:?}/$RUN_ID"
FRAMES="${VIDEO_FRAMES:?}"
cd "$WS"
test ! -e "$FRAMES"
export M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json
export REPLAY_VIEWS=wrist,base
"/home/howardchen/venvs/isaacsim-6.0.1/bin/python" -u "$HERE/重播_相機視角.py" \
  --run m8house_d2_unified_241 --reg evaluation/experiments/20261128_m8_house_r2w3c_scene.json \
  --out "$FRAMES" --every 16 --t-from 34.96 --headless --recorded-drawer-pose --exit-after-save \
  > "$DIR/render.log" 2>&1 &
render_pid=$!
echo "起 sim PID=$render_pid" > "$DIR/run.log"
trap 'kill -TERM "$render_pid" 2>/dev/null || true' EXIT
wait "$render_pid"
trap - EXIT
test -s "$FRAMES/replay_meta.json"
