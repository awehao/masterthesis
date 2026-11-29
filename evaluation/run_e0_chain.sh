#!/usr/bin/env bash
# 11/29 串接：E0 格局 A 有行人（run_e0.sh 321 A W，含補成功）收完 → 替身格局 B 冒煙一趟（M、有行人、種子 1；只核場景可跑，不調參）
#   → 替身兩物都進收納盒才放行 → E0 格局 B 無行人（run_e0b.sh B N）→ 格局 B 有行人（run_e0b.sh B W）。
#   替身沒放行 ⇒ 記 HOLD、不開 Isaac 格局 B，等人工判讀。stop 檔（evaluation/results/e0/stop）隨時中止。
cd "$(dirname "$0")/.."
R=evaluation/results/e0; LOG=$R/e0.log; D2=evaluation/results/motm_direct/d2; TAG=e0bM1
running() { ps -eo args | awk -v s="$1" '$1=="bash" && $2==s {f=1} END {exit !f}'; }
while running evaluation/run_e0.sh; do sleep 60; done
[ -f "$R/stop" ] && { echo "$(date +%T) chain：stop file" >> "$LOG"; exit 0; }
STUB_B="M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b D2_START=2.9,-4.1,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6 CYL_SEED=1"
while pgrep -f "[i]saac_m8_house" > /dev/null; do sleep 30; done
echo "$(date +%T) chain：替身格局 B 冒煙 $TAG 起跑" >> "$LOG"
# shellcheck disable=SC2086
bash mission/launch/run_stub.sh "$TAG" $STUB_B >> "$LOG" 2>&1 < /dev/null
sleep 60
for i in $(seq 1 240); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 15; done
sleep 60
NB=$(python3 -c "import json;d=json.load(open('$D2/${TAG}_stub.json'));print(len(d.get('bin_objs') or []))" 2>/dev/null || echo 0)
echo "$(date +%T) chain：替身 $TAG 結束，收納盒物件 $NB；監督末行：$(grep -v saved "$D2/$TAG.sup.log" 2>/dev/null | tail -n 1 | cut -c1-160)" >> "$LOG"
if [ "$NB" -lt 2 ]; then echo "$(date +%T) chain：HOLD（替身未兩物收納，不開 Isaac 格局 B）" >> "$LOG"; exit 0; fi
[ -f "$R/stop" ] && exit 0
bash evaluation/run_e0b.sh 341 B N
[ -f "$R/stop" ] && exit 0
bash evaluation/run_e0b.sh 341 B W
echo "$(date +%F_%T) chain：E0 格局 B 兩批完成" >> "$LOG"
