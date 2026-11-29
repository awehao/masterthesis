#!/usr/bin/env bash
# 11/29 Howard 選「先 Isaac 試 2 趟再決定」：格局 B 無行人、種子 1，M、S 各 1 趟（不補跑），看替身 e0bM1 的放盒淨空失敗是否在 Isaac 重現。
# 這兩趟就是 E0 格局 B 該兩格的第 1 次嘗試（照常寫 e0/runs.csv）。
cd "$(dirname "$0")/.."
R=evaluation/results/e0; LOG=$R/e0.log
LAYB="M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b START=2.9,-4.1,1.5708 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6"
STRICT="PICK_FLOW=0 PICK_PATH=0 DR_PATH=0 B_APP_SYNC=0 D2_BG_CONT=0 PASS_STOW_MOVE=0 D2_BIN_MOVE=0 PARK_STRICT=1"
until grep -q "H 開發替身 h2s 結束" evaluation/results/w1/w1.log && ! pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
echo "$(date +%T) e0b-probe：格局 B 無行人種子 1 M、S 各 1 趟（Howard 選先試 2 趟）" >> "$LOG"
for ST in M S; do
  EXTRA="CYL_SEED=1 D2_WALKERS=0 $LAYB"; [ "$ST" = S ] && EXTRA="$EXTRA $STRICT"
  N=$(( $(cat $R/runs.csv evaluation/results/w1/runs.csv evaluation/results/w2/runs.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 ))
  bash mission/launch/register_isaac.sh "$N" e0bp "E0 $ST×格局B×無行人 CYL_SEED=1（試跑）" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; continue; }
  while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
  # shellcheck disable=SC2086
  bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
  O=mission/logs/isaac_$N.out
  for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
  echo "$(date +%T) N$N $ST B N seed 1（試跑） : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
  echo "$N,$ST,B,N,1" >> "$R/runs.csv"
  sleep 60
done
echo "$(date +%T) e0b-probe：完成" >> "$LOG"
