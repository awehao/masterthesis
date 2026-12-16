#!/usr/bin/env bash
# 12/16：等 O 種子 3 補跑（chain_rerun_o3.sh PID）結束 ⇒ 放置位置檢查再跑一次（只會跑新增的 tv2：不限經過方向）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
P=${1:?PID}
while kill -0 $P 2>/dev/null; do sleep 20; done
sleep 30
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_place_1 --task place >> $B/scenario_panel_place_1/panel.log 2>&1
echo "place panel (tv2) exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_place_1/panel.log
