#!/usr/bin/env bash
# W2 補系統失敗（not_ready、Isaac 啟動卡住 no_data、分析失敗）：消融造成的失敗是結果、不補。
# 反覆找還沒有有效趟的 配置×種子（w2_summary.py --missing，嘗試 < 3），同設定重跑；硬碟剩不到 8 GB 就停。
cd "$(dirname "$0")/.."
R=evaluation/results/w2; LOG=$R/w2.log
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
declare -A CF=([B]="GRASP_BIAS_OBS=0" [C]="DR_AIM_K=0" [D]="GRASP_BIAS_OBS=0 DR_AIM_K=0" [E]="W2_DIRECT=1 GRASP_BIAS_OBS=0 DR_AIM_K=0" [F]="W2_N=1")
echo "$(date +%F_%T) fill w2 start git=$(git rev-parse --short HEAD)" >> "$LOG"
for ROUND in 1 2; do
  MISS=$($PY evaluation/w2_summary.py --missing)
  [ -z "$MISS" ] && break
  echo "$(date +%T) fill round $ROUND：$(echo "$MISS" | tr '\n' ';')" >> "$LOG"
  while read -r C K _; do
    [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
    [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G＜8G，停止" >> "$LOG"; exit 0; }
    N=$(( $(cut -d, -f1 "$R/runs.csv" | sort -n | tail -1) + 1 ))
    EXTRA="CYL_SEED=$K D2_WALKERS=0 ${CF[$C]}"
    bash mission/launch/register_isaac.sh "$N" w2 "W2 補系統失敗 $C CYL_SEED=$K（第 $ROUND 輪）" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; continue; }
    while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    echo "$(date +%T) N$N $C seed $K (fill) : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
    echo "$N,$C,$K" >> "$R/runs.csv"
    sleep 60
  done <<< "$MISS"
done
echo "$(date +%F_%T) FILL DONE w2：仍缺 $($PY evaluation/w2_summary.py --missing | wc -l) 格" >> "$LOG"
