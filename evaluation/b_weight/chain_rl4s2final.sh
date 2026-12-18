#!/usr/bin/env bash
# 12/18：等 rl_4 第二階段訓練結束 ⇒ 凍結最後策略為 rl_4s2/policy_final.npz ⇒ 最終比較：
#   行人情境 rl4s2w（p1／ctw／eaw／ebw × F／P6／g0／s2 × 3 趟；F 在 p1／ctw／eaw 沿用 rl_3 最終比較紀錄）
#   無行人 rl4s2n（ct／ea／eb；F／P6／g0 沿用，只跑 s2）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重; R=$B/rl_4s2
until grep -q "rl4s2 loop exited" $R/loop.log 2>/dev/null; do sleep 30; done
P=$(ls $R/policies/policy_v*.npz | sort | tail -1); cp "$P" $R/policy_final.npz; echo "$(basename $P)" > $R/policy_final.txt
for t in rl4s2w rl4s2n; do
  O=$B/scenario_panel_${t}_1; mkdir -p $O
  cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task $t >> $O/panel.log 2>&1
  echo "$t panel exited $(date '+%m-%d %H:%M:%S')" >> $O/panel.log
done
