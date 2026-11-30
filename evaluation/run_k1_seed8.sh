#!/usr/bin/env bash
# 11/30：K1 種子 8 的第 410 趟是系統例外（ROS context 失效、無控制紀錄），run_k1b.sh 的判定讀 world.log 失敗而漏補 ⇒ S1 串接結束後補跑（run_k1c.sh＝判定修正版）
cd "$(dirname "$0")/.."
running() { ps -eo args | awk -v s="$1" '$1=="bash" && $2==s {f=1} END {exit !f}'; }
while running evaluation/run_k1s1_chain.sh; do sleep 60; done
echo "$(date +%T) K1 種子 8 補跑（410 系統例外漏補）" >> evaluation/results/k1/k1.log
bash evaluation/run_k1c.sh 8 8
