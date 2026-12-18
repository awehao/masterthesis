#!/usr/bin/env bash
# 12/18 19:30：rl_4 第二階段 b。第二階段（rl_4s2，58 趟）狀態看不到行人（最近障礙物多是家具、3 s 預測窗短於放盒＋收臂）⇒ 停掉改：
#   RL4_OBS=walker（只看會動的障礙物、預測 8 s）、行人時間偏移集中在放盒／收臂會相遇的範圍（茶几 45–70、邊桌 A 60–80）、
#   網路權重接續 rl_4s2 v153、緩衝重新累積。訓練完凍結最後策略 ⇒ 最終比較 rl4s2w（行人）＋ rl4s2n（無行人）。
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; R=$B/rl_4s2b
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl4_loop.py $R --episodes ${1:-120} >> $R/loop.log 2>&1
echo "rl4s2b loop exited $(date '+%m-%d %H:%M:%S')" >> $R/loop.log
P=$(ls $R/policies/policy_v*.npz | sort | tail -1); cp "$P" $R/policy_final.npz; echo "$(basename $P)" > $R/policy_final.txt
for t in rl4s2w rl4s2n; do
  O=$B/scenario_panel_${t}_1; mkdir -p $O
  cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task $t >> $O/panel.log 2>&1
  echo "$t panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
done
