#!/usr/bin/env bash
# 12/16：等電視櫃／邊櫃補跑（chain_place2.sh PID）結束 ⇒ 速度上限檢查（scenario_panel.py --task speed）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
P=${1:?PID}
while kill -0 $P 2>/dev/null; do sleep 20; done
sleep 30
mkdir -p $B/scenario_panel_speed_1
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_speed_1 --task speed >> $B/scenario_panel_speed_1/panel.log 2>&1
echo "speed panel exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_speed_1/panel.log
