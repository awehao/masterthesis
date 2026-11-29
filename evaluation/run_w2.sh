#!/usr/bin/env bash
# W2 全身控制消融（方法導向計畫 20261127）：從完整住宅任務切段（同 W1：開門／圓柱取放收納／抽屜開＋取筆收納／關抽屜／回程開關門），
# 策略 M（移動中操作）、一般空間 r2w3、無行人、CYL_SEED 1–10；完整方法 A 沿用 W1 M×N 的成功趟。
#   B＝偏置固定（GRASP_BIAS_OBS=0）  C＝關 TCP 有界積分補償（DR_AIM_K=0）  D＝B＋C
#   E＝直接積分模型（W2_DIRECT=1，且 B＋C）  F＝預測一步（W2_N=1）
# W2_DIRECT／W2_N 需先 evaluation/patches/apply_w2_switches.py（預設關閉）。每種子 5 格順序依種子雜湊打亂；一次一個 Isaac。
# 用法：run_w2.sh [N0] [種子起=1] [種子迄=10] [配置清單=BCDEF（只跑這些；補跑用）]
cd "$(dirname "$0")/.."
N=${1:?N0}; K0=${2:-1}; K1=${3:-10}; ONLY=${4:-BCDEF}
R=evaluation/results/w2; mkdir -p "$R"; LOG=$R/w2.log
env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 evaluation/patches/apply_w2_switches.py --check >> "$LOG" 2>&1 || { echo "$(date +%T) W2 開關未套用，停止" >> "$LOG"; exit 1; }
declare -A CF=([B]="GRASP_BIAS_OBS=0" [C]="DR_AIM_K=0" [D]="GRASP_BIAS_OBS=0 DR_AIM_K=0" [E]="W2_DIRECT=1 GRASP_BIAS_OBS=0 DR_AIM_K=0" [F]="W2_N=1")
declare -A NM=([B]="偏置固定" [C]="關 TCP 積分補償" [D]="偏置固定＋關積分" [E]="直接積分模型" [F]="預測一步")
echo "$(date +%F_%T) batch w2 N0=$N seeds=$K0-$K1 git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq "$K0" "$K1"); do
  ORDER=$(python3 -c "import random;c=list('BCDEF');random.Random($K*104729).shuffle(c);print(' '.join(c))")
  for C in $ORDER; do
    [[ "$ONLY" == *"$C"* ]] || continue
    [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)          # 11/29：07:51 硬碟滿 ⇒ 第 316 趟導航參數寫不出、之後 24 趟登錄失敗；剩不到 8 GB 就停
    [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G＜8G，停止" >> "$LOG"; exit 0; }
    EXTRA="CYL_SEED=$K D2_WALKERS=0 ${CF[$C]}"
    bash mission/launch/register_isaac.sh "$N" w2 "W2 $C（${NM[$C]}）M×一般空間 CYL_SEED=$K" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; N=$((N + 1)); continue; }
    while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    echo "$(date +%T) N$N $C seed $K : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
    echo "$N,$C,$K" >> "$R/runs.csv"
    N=$((N + 1))
    sleep 60
  done
done
echo "$(date +%F_%T) BATCH DONE w2" >> "$LOG"
