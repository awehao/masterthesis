#!/usr/bin/env bash
# 12/18：收臂上限（放盒 ×1.5 固定；收臂關節速度 ×2／×2.5／×3 × 茶几／邊桌 A／邊桌 B × 3 趟＝27 趟；F／P6 沿用 phase_1 紀錄）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; O=$B/scenario_panel_stowmax_1
mkdir -p $O
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task stowmax >> $O/panel.log 2>&1
echo "stowmax panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
