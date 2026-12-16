#!/usr/bin/env bash
# 12/16：速度檢查第二輪（vmax 基準 8 趟）→ RL 訓練 rl_2（權重＋車速）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
cd $M
env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_speed_1 --task speed >> $B/scenario_panel_speed_1/panel.log 2>&1
echo "speed panel (vmax) exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_speed_1/panel.log
sleep 30
env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl_loop.py $B/rl_2 --episodes 300 >> $B/rl_2/loop.log 2>&1
echo "rl_2 exited $(date '+%m-%d %H:%M:%S')" >> $B/rl_2/loop.log
