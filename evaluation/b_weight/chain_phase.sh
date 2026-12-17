#!/usr/bin/env bash
# 12/17：分階段速度檢查（F 權重固定；抓取／放盒／收臂各 ×1 或 ×1.5，2³ 組 × 茶几／邊桌 A／邊桌 B × 3 趟＝72 趟）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; O=$B/scenario_panel_phase_1
mkdir -p $O
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task phase >> $O/panel.log 2>&1
echo "phase panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
