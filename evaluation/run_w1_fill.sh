#!/usr/bin/env bash
# W1 補成功趟（11/28 Howard「40 趟我要看到都是成功後的比較數據，失敗的沒意義」）：
# 等 run_w1.sh 主批次結束（w1.log 出現 BATCH DONE w1 或 stop file）後，反覆找還沒有成功趟的格（w1_summary.py --missing：
# 策略×空間×種子、嘗試次數 < 6；11/28 21:00 Howard「希望可以跑到 40 趟成功」由 3 改 6），用同一組設定（同 CYL_SEED、同空間、同策略旗標）重跑，直到每格都有成功趟或達上限。
# 失敗趟保留在 runs.csv 與 runs/ 下（嘗試次數在彙整中揭露）；比較只取每格首次成功那趟。
cd "$(dirname "$0")/.."
R=evaluation/results/w1; LOG=$R/w1.log
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
STRICT="PICK_FLOW=0 PICK_PATH=0 DR_PATH=0 B_APP_SYNC=0 D2_BG_CONT=0 PASS_STOW_MOVE=0 D2_BIN_MOVE=0 PARK_STRICT=1"
until grep -q "BATCH DONE w1\|stop file" "$LOG"; do sleep 60; done
[ -f "$R/stop" ] && exit 0
echo "$(date +%F_%T) fill w1 start git=$(git rev-parse --short HEAD)" >> "$LOG"
for ROUND in 1 2 3 4 5; do
  MISS=$($PY evaluation/w1_summary.py --missing)
  [ -z "$MISS" ] && break
  echo "$(date +%T) fill round $ROUND：$(echo "$MISS" | tr '\n' ';')" >> "$LOG"
  while read -r ST SP K _; do
    [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    N=$(( $(cut -d, -f1 "$R/runs.csv" | sort -n | tail -1) + 1 ))
    EXTRA="CYL_SEED=$K D2_WALKERS=0"
    [ "$SP" = "C" ] && EXTRA="$EXTRA M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json"
    [ "$ST" = "S" ] && EXTRA="$EXTRA $STRICT"
    DESC="W1 補成功趟 $ST×$SP CYL_SEED=$K（第 $ROUND 輪）"
    bash mission/launch/register_isaac.sh "$N" w1 "$DESC" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; continue; }
    while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    echo "$(date +%T) N$N $ST $SP seed $K (fill) : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
    echo "$N,$ST,$SP,$K" >> "$R/runs.csv"
    sleep 60
  done <<< "$MISS"
done
echo "$(date +%F_%T) FILL DONE w1：仍缺 $($PY evaluation/w1_summary.py --missing | wc -l) 格" >> "$LOG"
