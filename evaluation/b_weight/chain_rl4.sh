#!/usr/bin/env bash
# 12/18：rl_4 第一階段（F 權重固定、分階段速度決策；訓練 茶几／邊桌 A，評估另含邊桌 B；開頭 RL4-zero 3 趟）
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/rl_4
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl4_loop.py $O --episodes ${1:-120} >> $O/loop.log 2>&1
echo "rl4 loop exited $(date '+%m-%d %H:%M:%S')" >> $O/loop.log
