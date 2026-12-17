#!/usr/bin/env bash
# 12/17：等 rl_3 訓練（rl_loop PID）結束 ⇒ 凍結最終策略 ⇒ 最終比較（F／vmax／RL，5 情境×3 趟）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
P=${1:?rl_loop PID}
while kill -0 $P 2>/dev/null; do sleep 30; done
sleep 30
cp $B/rl_3/policy.npz $B/rl_3/policy_final.npz
mkdir -p $B/rl_3/final_logs $B/scenario_panel_final_1
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_final_1 --task final >> $B/scenario_panel_final_1/panel.log 2>&1
echo "final panel exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_final_1/panel.log
