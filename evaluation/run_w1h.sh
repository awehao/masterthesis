#!/usr/bin/env bash
# W1 第三策略 H＝Holistic 反應式全身 QP（evaluation/holistic_qp.py，HOLISTIC=1；其餘任務旗標同 M＝task.env 現行，含移動中抓取）。
# 空間 N（r2w3）／C（r2w3c）× CYL_SEED 1–10，無行人（同 W1 M／S）。每種子 2 格順序依種子雜湊打亂；主批次後補到首次成功（w1_summary.py --missing，上限 6；Howard 11/28 只比成功趟）。
# 用法：run_w1h.sh [N0] [種子起=1] [種子迄=10]
cd "$(dirname "$0")/.."
N=${1:?N0}; K0=${2:-1}; K1=${3:-10}
R=evaluation/results/w1; mkdir -p "$R"; LOG=$R/w1.log
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
run_one() {   # $1 空間 $2 種子 $3 標記
  local SP=$1 K=$2 TAG=$3
  FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
  [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G＜8G，停止" >> "$LOG"; exit 0; }
  [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
  local EXTRA="CYL_SEED=$K D2_WALKERS=0 HOLISTIC=1"
  [ "$SP" = "C" ] && EXTRA="$EXTRA M8_SCENE_REG=20261128_m8_house_r2w3c_scene.json"
  local N_=$(( $(cat "$R/runs.csv" evaluation/results/e0/runs.csv evaluation/results/w2/runs.csv evaluation/results/e0/runs_b_v1_probe.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 )); [ "$N_" -lt "$N" ] && N_=$N
  bash mission/launch/register_isaac.sh "$N_" w1h "W1 H（Holistic 反應式全身 QP）×$SP（$([ "$SP" = N ] && echo 一般空間 || echo 受限空間)）CYL_SEED=$K$TAG" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N_ 登錄失敗" >> "$LOG"; return; }
  while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
  # shellcheck disable=SC2086
  bash mission/launch/run_isaac.sh "$N_" $EXTRA >> "$LOG" 2>&1 < /dev/null
  local O=mission/logs/isaac_$N_.out
  for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
  echo "$(date +%T) N$N_ H $SP seed $K$TAG : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
  echo "$N_,H,$SP,$K" >> "$R/runs.csv"
  sleep 60
}
echo "$(date +%F_%T) batch w1h N0=$N seeds=$K0-$K1 git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq "$K0" "$K1"); do
  ORDER=$(python3 -c "import random;c=['N','C'];random.Random($K*7919+72).shuffle(c);print(' '.join(c))")
  for SP in $ORDER; do run_one "$SP" "$K" ""; done
done
for ROUND in 1 2 3 4 5; do
  MISS=$($PY evaluation/w1_summary.py --missing | awk '$1=="H"')
  [ -z "$MISS" ] && break
  echo "$(date +%T) w1h fill round $ROUND：$(echo "$MISS" | tr '\n' ';')" >> "$LOG"
  while read -r _ SP K _; do run_one "$SP" "$K" "（補成功，第 $ROUND 輪）"; done <<< "$MISS"
done
echo "$(date +%F_%T) BATCH DONE w1h：仍缺 $($PY evaluation/w1_summary.py --missing | awk '$1=="H"' | wc -l) 格" >> "$LOG"
