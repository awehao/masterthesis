#!/usr/bin/env bash
# 在共用 Isaac 互斥鎖與溫度守護下執行 算圖_相機視角_受限空間.sh；鎖忙碌就等，不打斷既有工作。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
cd "$WS"
export GUARD_RUNS_DIR="${GUARD_RUNS_DIR:?}"
export RUN_ID=render_241_wrist_base
export ROS_DOMAIN_ID=98
export VIDEO_FRAMES="${VIDEO_FRAMES:?}"
export RUNNER="$HERE/算圖_相機視角_受限空間.sh"
mkdir -p "$GUARD_RUNS_DIR"
for attempt in $(seq 1 240); do
  set +e; bash evaluation/run_guarded_v3.sh; rc=$?; set -e
  [ "$rc" = 0 ] && break
  [ "$rc" != 95 ] && { echo "重播未完成，rc=$rc"; exit "$rc"; }
  echo "等待既有 Isaac 工作釋放互斥鎖（$attempt/240）"; sleep 15
done
test -s "$VIDEO_FRAMES/replay_meta.json"
echo "算圖完成：$VIDEO_FRAMES"
