#!/usr/bin/env bash
# 用法：seg_batch.sh <清單檔>；每行：TAG KEY=VAL ...
M=/home/howardchen/masterthesis; D=$M/evaluation/results/motm_direct/d2
while read -r TAG ARGS; do
  [ -z "$TAG" ] && continue; case "$TAG" in \#*) continue;; esac
  [ -f $D/${TAG}_stub.json ] && { echo "$TAG 已有結果，略過"; continue; }
  for i in $(seq 1 60); do t=$(cat /sys/class/hwmon/hwmon2/temp1_input); [ $t -le 75000 ] && break; sleep 10; done
  echo "$(date +%H:%M:%S) $TAG $ARGS (CPU $((t/1000))°C)"
  bash $M/mission/launch/run_seg.sh $TAG $ARGS > /dev/null 2>&1
  for i in $(seq 1 120); do [ -f $D/${TAG}_stub.json ] && break; [ -f $D/${TAG}r_stub.json ] && break; sleep 5; done
  sleep 15
  for i in $(seq 1 30); do pgrep -f "[r]un_d2_stub.sh" >/dev/null || break; sleep 3; done
  env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 $M/evaluation/b_weight/seg_score.py $TAG --append $M/後續研究/B_學習式權重/seg_runs.jsonl
done < "$1"
echo "batch done $(date +%H:%M:%S)"
