#!/usr/bin/env bash
# 11/28 20:46 VS Code 重開連帶結束 run_w1.sh（第 251 趟已登錄未起跑）⇒ 接續：先跑種子 3 剩下的 S:C（N251），再 run_w1.sh 252 種子 4–10。
cd "$(dirname "$0")/.."
R=evaluation/results/w1; LOG=$R/w1.log
STRICT="PICK_FLOW=0 PICK_PATH=0 DR_PATH=0 B_APP_SYNC=0 D2_BG_CONT=0 PASS_STOW_MOVE=0 D2_BIN_MOVE=0 PARK_STRICT=1"
echo "$(date +%F_%T) resume w1（VS Code 重開中斷）N251 S C seed 3 → run_w1.sh 252 4 10" >> "$LOG"
N=251; K=3; EXTRA="CYL_SEED=$K D2_WALKERS=0 M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json $STRICT"
bash mission/launch/register_isaac.sh "$N" w1 "W1 S（嚴格停車操作）×C（受限空間）CYL_SEED=$K" "$EXTRA" > /dev/null 2>&1 < /dev/null || echo "$(date +%T) N$N 登錄失敗" >> "$LOG"
while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
# shellcheck disable=SC2086
bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
O=mission/logs/isaac_$N.out
for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
echo "$(date +%T) N$N S C seed $K : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
echo "$N,S,C,$K" >> "$R/runs.csv"
sleep 60
bash evaluation/run_w1.sh 252 4 10 < /dev/null
