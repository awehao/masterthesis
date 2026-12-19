#!/usr/bin/env bash
# 12/19 新 ka 驗證串接：行人情境面板 kaw（18 趟新跑）→ 完整任務 mission_check2（9 趟）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
O=$B/scenario_panel_kaw_1; mkdir -p $O
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task kaw >> $O/panel.log 2>&1
echo "kaw panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
O2=$B/mission_check2_1; mkdir -p $O2
bash $M/evaluation/b_weight/mission_check2.sh $O2 1 2 3 >> $O2/check.log 2>&1
