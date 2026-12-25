#!/usr/bin/env bash
# 12/20 一組設定跑完整任務種子 1–3，失敗同種子重跑（每種子最多 3 趟，只比成功趟）。用法：mission_set.sh <標籤前綴，如 bm5> <組，見 mission_one.sh>
M=/home/howardchen/masterthesis; OUT=${OUT:-$M/後續研究/B_學習式權重/mission_check2_1}; PFX=$1; K=$2
for s in 1 2 3; do
  for a in "" b c; do
    TAG=${PFX}_${K}_s${s}${a}
    bash $M/evaluation/b_weight/mission_one.sh $OUT $TAG $s $K
    ok=$(grep -a "\"tag\": \"${TAG}r\?\"" $OUT/runs.jsonl | tail -n 1 | grep -c '"ok": true')
    [ "$ok" = 1 ] && break
  done
done
for p in $(pgrep -f "[s]tub_end_guard.sh ${PFX}_"); do kill $p; done
echo "mission_set $PFX $K done $(date '+%m-%d %H:%M:%S')"
