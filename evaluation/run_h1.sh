#!/usr/bin/env bash
# H1 預測步數曲線（12/01 Howard「做一下 n 的實驗」；方法導向計畫 20261127 選配 H1）：
# 策略 M（移動中操作）、一般空間 r2w3、無行人、CYL_SEED 1–10（同 W1／W2）；N＝20 沿用 W1 M×一般空間（現行完整方法）。
# 本批 N ∈ {1, 5, 10}：WB_N＝k 讓全部全身求解器（抓取／取物、開門、穿門、關門的 B.N）同時改 k 步，dt 0.05 不變；導航節點仍 20 步。
#   （W2 的 F＝W2_N=1 只縮共用求解器、開門段仍 20 步 ⇒ 範圍不同，不混用。）
# 取樣：每格（N, 種子）首次完整成功；主輪後失敗格同設定補跑，總嘗試上限 3（Howard 11/28）；某 N 主輪 0 成功 ⇒ 不補跑（系統性失敗即結果）。
# 用法：run_h1.sh <N0> [種子起=1] [種子迄=10] [步數清單="1 5 10"]
cd "$(dirname "$0")/.."
N=${1:?N0}; K0=${2:-1}; K1=${3:-10}; NS=${4:-"1 5 10"}
R=evaluation/results/h1; mkdir -p "$R"; LOG=$R/h1.log
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
run_one() {   # $1 步數 $2 種子 $3 標記
  local HN=$1 K=$2 TAG=$3
  FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
  [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G＜8G，停止" >> "$LOG"; exit 0; }
  [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
  [ -f "$R/pause" ] && echo "$(date +%T) pause file：等替身／開發趟" >> "$LOG"
  while [ -f "$R/pause" ]; do sleep 30; done
  local EXTRA="CYL_SEED=$K D2_WALKERS=0 WB_N=$HN"
  local N_=$(( $(cat evaluation/results/*/runs.csv evaluation/results/e0/runs_b_v1_probe.csv evaluation/results/e0h/probe.csv 2>/dev/null | cut -d, -f1 | grep -E "^[0-9]+$" | sort -n | tail -1) + 1 )); [ "$N_" -lt "$N" ] && N_=$N   # 趟號全域連號
  while [ -d "evaluation/runs/m8house_d2_unified_$N_" ] || [ -f "evaluation/experiments/20261119_m8_house_d2_unified${N_}_registration.json" ]; do N_=$((N_ + 1)); done
  bash mission/launch/register_isaac.sh "$N_" h1s5a "H1 預測 $HN 步 M×一般空間 CYL_SEED=$K$TAG" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N_ 登錄失敗" >> "$LOG"; return; }
  while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
  # shellcheck disable=SC2086
  bash mission/launch/run_isaac.sh "$N_" $EXTRA >> "$LOG" 2>&1 < /dev/null
  local O=mission/logs/isaac_$N_.out
  for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
  echo "$(date +%T) N$N_ H1 N=$HN seed $K$TAG : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
  echo "$N_,$HN,$K" >> "$R/runs.csv"
  sleep 60
}
echo "$(date +%F_%T) batch h1 N0=$N seeds=$K0-$K1 步數=$NS git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq "$K0" "$K1"); do
  ORDER=$(python3 -c "import random;c='$NS'.split();random.Random($K*7919).shuffle(c);print(' '.join(c))")
  for HN in $ORDER; do run_one "$HN" "$K" ""; done
done
for ROUND in 1 2; do
  MISS=$($PY evaluation/h1_summary.py --missing "$NS")
  [ -z "$MISS" ] && break
  echo "$(date +%T) fill round $ROUND：$(echo "$MISS" | tr '\n' ';')" >> "$LOG"
  while read -r HN K; do run_one "$HN" "$K" "（補成功，第 $ROUND 輪）"; done <<< "$MISS"
done
echo "$(date +%F_%T) BATCH DONE h1：仍缺 $($PY evaluation/h1_summary.py --missing "$NS" | wc -l) 格" >> "$LOG"
