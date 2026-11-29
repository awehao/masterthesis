#!/usr/bin/env bash
# 11/29 格局 B v2 替身 e0bM2 完整成功 ⇒ E0 格局 B 正式批次：無行人 → 有行人（M、S；每格補到首次成功，上限 6；暫停檔可在兩趟之間插替身）。
cd "$(dirname "$0")/.."
R=evaluation/results/e0; LOG=$R/e0.log
echo "$(date +%T) e0b-chain：格局 B v2 正式批次開始（B N → B W，策略 MS）" >> "$LOG"
N0=$(( $(cat $R/runs.csv evaluation/results/w1/runs.csv evaluation/results/w2/runs.csv $R/runs_b_v1_probe.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 ))
[ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" B N 1 10 MS
[ -f "$R/stop" ] || bash evaluation/run_e0b.sh "$N0" B W 1 10 MS
echo "$(date +%F_%T) e0b-chain：完成" >> "$LOG"
