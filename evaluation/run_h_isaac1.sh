#!/usr/bin/env bash
# 11/30：MotM 外部基線（Holistic＋MotM 架構＋設定點補償）Isaac 單趟：格局 A、無行人、種子 1（替身 m12s–m15s 卡在關抽屜夾空，替身接觸模型粗略 ⇒ 先看 Isaac）
cd "$(dirname "$0")/.."
LOG=evaluation/results/e0/e0.log
HX="HOLISTIC=1 HOL_SPCOMP=1 HOL_MOTM=1 HOL_K=4 HOL_ARR_MM=1.0 HOL_ARR_DEG=0.5 HOL_ARR_OUT_MM=2.0 HOL_ARR_OUT_DEG=1.0"
N=$(( $(cat evaluation/results/*/runs.csv evaluation/results/e0/runs_b_v1_probe.csv 2>/dev/null | cut -d, -f1 | grep -E "^[0-9]+$" | sort -n | tail -1) + 1 ))
while [ -d evaluation/runs/m8house_d2_unified_$N ] || [ -f evaluation/experiments/20261119_m8_house_d2_unified${N}_registration.json ]; do N=$((N + 1)); done
EXTRA="CYL_SEED=1 D2_WALKERS=0 $HX"
bash mission/launch/register_isaac.sh "$N" hm1 "MotM 外部基線 Isaac 試跑：格局A 無行人 CYL_SEED=1" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; exit 1; }
while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
# shellcheck disable=SC2086
bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
O=mission/logs/isaac_$N.out
for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
echo "$(date +%T) N$N H(MotM) A N seed 1（Isaac 試跑） : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
mkdir -p evaluation/results/e0h; echo "$N,H,A,N,1" >> evaluation/results/e0h/probe.csv
