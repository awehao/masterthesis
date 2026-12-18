#!/usr/bin/env bash
# 12/18：rl_4 最終比較（RL4-zero、RL4 凍結 v99 × 茶几／邊桌 A／邊桌 B × 3 趟＝18 趟；F／P6 沿用 phase_1）
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/scenario_panel_rl4final_1
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task rl4final >> $O/panel.log 2>&1
echo "rl4final panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
