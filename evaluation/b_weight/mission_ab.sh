#!/usr/bin/env bash
# 12/25 多組設定交錯跑完整任務（種子 1–3；同種子先各組跑一趟再換下一個種子，失敗同種子重跑、每種子最多 3 趟）。用法：OUT=<資料夾> mission_ab.sh <標籤前綴> <組,組,…> [種子,種子,…]
M=/home/howardchen/masterthesis; OUT=${OUT:?要給 OUT}; PFX=$1; IFS=, read -ra KS <<< "$2"; IFS=, read -ra SS <<< "${3:-1,2,3}"
mkdir -p "$OUT"
for s in "${SS[@]}"; do for K in "${KS[@]}"; do
  for a in "" b c; do
    TAG=${PFX}_${K}_s${s}${a}
    [ -f "$OUT/stop" ] && { echo "stop"; exit 0; }
    bash $M/evaluation/b_weight/mission_one.sh "$OUT" "$TAG" "$s" "$K"
    ok=$(grep -a "\"tag\": \"${TAG}r\?\"" "$OUT/runs.jsonl" | tail -n 1 | grep -c '"ok": true')
    [ "$ok" = 1 ] && break
  done
done; done
for p in $(pgrep -f "[s]tub_end_guard.sh ${PFX}_"); do kill $p; done
echo "mission_ab $PFX done $(date '+%m-%d %H:%M:%S')"
