#!/usr/bin/env bash
# 12/18：開門段分階段速度（原權重；收臂／穿門 ×1 或 ×1.5；名目／行人 × 3 趟＝24 趟；收尾 pick_phase）
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/scenario_panel_doorspeed_1
mkdir -p $O
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task doorspeed >> $O/panel.log 2>&1
echo "doorspeed panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
