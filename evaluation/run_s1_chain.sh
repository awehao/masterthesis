#!/usr/bin/env bash
# 11/30：K1 跑完 → 套 S1 開關（patches/apply_s1_switch.py，預設關閉）→ run_s1.sh
cd "$(dirname "$0")/.."
running() { ps -eo args | awk -v s="$1" '$1=="bash" && $2==s {f=1} END {exit !f}'; }
while running evaluation/run_k1.sh; do sleep 60; done
while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
mkdir -p evaluation/results/s1
echo "$(date +%T) s1-chain：K1 結束；套 S1 開關：$(env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 evaluation/patches/apply_s1_switch.py 2>&1 | tr '\n' ' ')" >> evaluation/results/s1/s1.log
bash evaluation/run_s1.sh
