#!/usr/bin/env bash
# 11/28 Howard「那用有沒有預測跑住宅任務」：住宅任務（現行 task.env：四位行人、移動中操作）A 有預測（原樣）vs B 沒預測（NAV_ZERO_OBS_VEL=1：
# 導航前端送給全身控制器的會車層＋CBF 與導航自身的行人速度都設 0；追蹤器、關聯、目前幾何不變）。
# 種子＝CYL_SEED 1–5，每種子 A、B 各一趟、順序交替（奇數種子先 A、偶數先 B）；趟號 N0 起連號。一次一個 Isaac（run_isaac.sh 自帶互斥與溫度等待）。
# 用法：run_house_pred.sh [N0=230] [種子=1,2,3,4,5]
cd "$(dirname "$0")/.."
N=${1:-230}; IFS=, read -ra SEEDS <<< "${2:-1,2,3,4,5}"
LOG=evaluation/results/house_pred/house_pred.log; mkdir -p "$(dirname "$LOG")"
echo "$(date +%F_%T) batch house_pred N0=$N seeds=${SEEDS[*]} git=$(git rev-parse --short HEAD)" >> "$LOG"
for S in "${SEEDS[@]}"; do
  if [ $((S % 2)) -eq 1 ]; then ORD="A B"; else ORD="B A"; fi
  for C in $ORD; do
    [ -f evaluation/results/house_pred/stop ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    EXTRA="CYL_SEED=$S"; DESC="住宅任務有無預測對照 $C（CYL_SEED=$S）"
    [ "$C" = "B" ] && { EXTRA="$EXTRA NAV_ZERO_OBS_VEL=1"; DESC="$DESC：NAV_ZERO_OBS_VEL=1 行人速度設 0"; }
    bash mission/launch/register_isaac.sh "$N" house_pred "$DESC" "$EXTRA" > /dev/null 2>&1 || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; N=$((N + 1)); continue; }
    while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done   # 至多 100 分鐘（含等溫度）
    echo "$(date +%T) N$N $C seed $S : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
    echo "$N,$C,$S" >> evaluation/results/house_pred/runs.csv
    N=$((N + 1))
    sleep 60
  done
done
echo "$(date +%F_%T) BATCH DONE house_pred" >> "$LOG"
