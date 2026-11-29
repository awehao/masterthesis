#!/usr/bin/env bash
# 11/29 Howard「好繼續 e0」：W1 Holistic 串接（run_h_chain.sh）結束後接 E0 剩餘批次（run_e0b.sh，全部補到首次成功、上限 6）：
#   1. 替身格局 B 冒煙 e0bM1（M、有行人、種子 1；只核場景可跑，不調參）→ 兩物入盒才跑格局 B，否則記 HOLD-B 並跳過 B；
#   2. 格局 B 無行人 → 格局 B 有行人（策略 MSH；W1 H 沒有完成則 MS）；
#   3. 格局 A 補 H：無行人、有行人（W1 H 完成才跑）。
cd "$(dirname "$0")/.."
R=evaluation/results/e0; LOG=$R/e0.log; D2=evaluation/results/motm_direct/d2; TAG=e0bM1
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
running() { ps -eo args | awk -v s="$1" '$1=="bash" && $2==s {f=1} END {exit !f}'; }
while running evaluation/run_e0.sh || running evaluation/run_h_chain.sh || running evaluation/run_w1h.sh; do sleep 60; done
while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
[ -f "$R/stop" ] && exit 0
if grep -q "h-chain：W1 H 完成" evaluation/results/w1/w1.log; then STS=MSH; HOK=1; else STS=MS; HOK=0; fi
echo "$(date +%T) e0-after：W1 H 完成=$HOK ⇒ 格局 B 策略 $STS；替身格局 B 冒煙 $TAG" >> "$LOG"
STUB_B="M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b D2_START=2.9,-4.1,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6 CYL_SEED=1"
# shellcheck disable=SC2086
bash mission/launch/run_stub.sh "$TAG" $STUB_B >> "$LOG" 2>&1 < /dev/null
sleep 60
for i in $(seq 1 280); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 15; done
sleep 60
NB=$($PY -c "import json;d=json.load(open('$D2/${TAG}_stub.json'));print(len(d.get('bin_objs') or []))" 2>/dev/null || echo 0)
echo "$(date +%T) e0-after：替身 $TAG 結束，收納盒物件 $NB；監督末行：$(grep -v saved "$D2/$TAG.sup.log" 2>/dev/null | tail -n 1 | cut -c1-160)" >> "$LOG"
N0=$(( $(cat evaluation/results/e0/runs.csv evaluation/results/w1/runs.csv evaluation/results/w2/runs.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 ))
if [ "$NB" -ge 2 ]; then
  [ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" B N 1 10 "$STS"
  [ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" B W 1 10 "$STS"
else
  echo "$(date +%T) e0-after：HOLD-B（替身未兩物收納，不跑格局 B）" >> "$LOG"
fi
if [ "$HOK" = 1 ]; then
  [ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" A N 1 10 H
  [ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" A W 1 10 H
fi
echo "$(date +%F_%T) e0-after：完成" >> "$LOG"
