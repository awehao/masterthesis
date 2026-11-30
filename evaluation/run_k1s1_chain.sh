#!/usr/bin/env bash
# 11/30 12:05：K1 系統失敗判定修正（舊版把控制器已停的 not_ready 當系統失敗重跑）⇒ K1 種子 3–10（run_k1b.sh）→ 套 S1 開關 → run_s1.sh
cd "$(dirname "$0")/.."
while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
echo "$(date +%T) k1s1-chain：K1 改用修正版自種子 3" >> evaluation/results/k1/k1.log
bash evaluation/run_k1b.sh 3 10
mkdir -p evaluation/results/s1
echo "$(date +%T) k1s1-chain：K1 結束；套 S1 開關：$(env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 evaluation/patches/apply_s1_switch.py 2>&1 | tr '\n' ' ')" >> evaluation/results/s1/s1.log
bash evaluation/run_s1.sh
