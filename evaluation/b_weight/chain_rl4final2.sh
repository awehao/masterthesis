#!/usr/bin/env bash
# 12/18：等 rl4final 跑完 ⇒ 沿用其紀錄，加跑 g0（原選位＋原速抓取、v99 放盒／收臂）、g1（新選位＋原速抓取、v99 放盒／收臂）× 3 位置 × 3 趟
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; O=$B/scenario_panel_rl4final2_1
until grep -q "rl4final panel exited" $B/scenario_panel_rl4final_1/panel.log 2>/dev/null; do sleep 30; done
mkdir -p $O; [ -s $O/runs.jsonl ] || cp $B/scenario_panel_rl4final_1/runs.jsonl $O/runs.jsonl
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task rl4final2 >> $O/panel.log 2>&1
echo "rl4final2 panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
