#!/usr/bin/env bash
# 12/19：最終比較補跑。等 rl4s2n 結束 ⇒ (1) rl4s2w 加 --no-base-skip 補 ebw（F 第 1 趟淨空中止使整個情境被跳過）；
# (2) s2 在 p1 的 r1 是設定錯誤（final_logs 資料夾不存在、控制器中斷）⇒ 補 r4 取代。
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; W=$B/scenario_panel_rl4s2w_1
until grep -q "rl4s2n panel exited" $B/scenario_panel_rl4s2n_1/panel.log 2>/dev/null; do sleep 30; done
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $W --task rl4s2w --no-base-skip >> $W/panel.log 2>&1
echo "rl4s2w ebw panel exited $(date '+%m-%d %H:%M:%S')" >> $W/panel.log
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rerun_one.py $W --task rl4s2w p1 s2 4 "r1 決策紀錄資料夾不存在、控制器中斷（設定錯誤，非策略失敗）" >> $W/panel.log 2>&1
echo "rl4s2fix exited $(date '+%m-%d %H:%M:%S')" >> $W/panel.log
