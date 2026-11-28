#!/usr/bin/env bash
# W1 全身外部基線（11/28 Howard 選「從完整任務切段」）：完整住宅任務一趟同時得到 開門／圓柱取放收納／抽屜開＋取筆收納／關抽屜／回程關門 各段，
# 各段從進入事件算到離開事件（第八次進度報告素材/產生程式/seed_batch_analyze.py 的 marks／seg_s）。
# 策略：M＝WB-MPC 移動中操作（現行 task.env）；S＝WB-MPC 嚴格停車後接近（11/26 種子批次旗標）。Holistic 之後補。
# 空間：N＝一般（r2w3）；C＝受限（r2w3c：茶几西側、抽屜櫃前、門臥室側各加兩個方盒）。無行人（D2_WALKERS=0；行人留給 E0）。
# 種子＝CYL_SEED 1–10；每種子 4 格（M/S × N/C）順序依種子雜湊打亂。趟號 N0 起連號；一次一個 Isaac。
# 用法：run_w1.sh [N0=240] [種子起=1] [種子迄=10]
cd "$(dirname "$0")/.."
N=${1:-240}; K0=${2:-1}; K1=${3:-10}
R=evaluation/results/w1; mkdir -p "$R"; LOG=$R/w1.log
STRICT="PICK_FLOW=0 PICK_PATH=0 DR_PATH=0 B_APP_SYNC=0 D2_BG_CONT=0 PASS_STOW_MOVE=0 D2_BIN_MOVE=0 PARK_STRICT=1"
echo "$(date +%F_%T) batch w1 N0=$N seeds=$K0-$K1 git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq "$K0" "$K1"); do
  ORDER=$(python3 -c "import random;c=['M:N','M:C','S:N','S:C'];random.Random($K*7919).shuffle(c);print(' '.join(c))")
  for CELL in $ORDER; do
    [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    ST=${CELL%:*}; SP=${CELL#*:}
    EXTRA="CYL_SEED=$K D2_WALKERS=0"
    [ "$SP" = "C" ] && EXTRA="$EXTRA M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json"
    [ "$ST" = "S" ] && EXTRA="$EXTRA $STRICT"
    DESC="W1 $ST（$([ "$ST" = M ] && echo 移動中操作 || echo 嚴格停車操作)）×$SP（$([ "$SP" = N ] && echo 一般空間 || echo 受限空間)）CYL_SEED=$K"
    bash mission/launch/register_isaac.sh "$N" w1 "$DESC" "$EXTRA" > /dev/null 2>&1 || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; N=$((N + 1)); continue; }
    while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    echo "$(date +%T) N$N $ST $SP seed $K : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
    echo "$N,$ST,$SP,$K" >> "$R/runs.csv"
    N=$((N + 1))
    sleep 60
  done
done
echo "$(date +%F_%T) BATCH DONE w1" >> "$LOG"
