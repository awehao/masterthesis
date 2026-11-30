#!/usr/bin/env bash
# 11/30：E0 H 後續三個條件（格局 A 有行人、B 無行人、B 有行人）；等目前的 run_e0h.sh（A 無行人）結束才接
cd "$(dirname "$0")/.."
P0=${1:?等待的批次 PID}; while kill -0 "$P0" 2>/dev/null; do sleep 60; done
for C in "A W" "B N" "B W"; do
  [ -f evaluation/results/e0/stop ] && exit 0
  # shellcheck disable=SC2086
  bash evaluation/run_e0h.sh 429 $C 1 10 H
done
echo "$(date +%F_%T) E0 H 四條件全部結束" >> evaluation/results/e0/e0.log
