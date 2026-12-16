#!/usr/bin/env bash
# 12/16：等整趟比較（mission_check.sh，PID 參數）結束 ⇒ 放置位置檢查（scenario_panel.py --task place）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
P=${1:?mission_check PID}
while kill -0 $P 2>/dev/null; do sleep 20; done
sleep 30
mkdir -p $B/scenario_panel_place_1
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_place_1 --task place >> $B/scenario_panel_place_1/panel.log 2>&1
echo "place panel exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_place_1/panel.log
