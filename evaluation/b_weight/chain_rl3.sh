#!/usr/bin/env bash
# 12/17：RL 訓練 rl_3（權重＋車速；經過速度鎖最慢）
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
cd $M
env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl_loop.py $B/rl_3 --episodes 300 >> $B/rl_3/loop.log 2>&1
echo "rl_3 exited $(date '+%m-%d %H:%M:%S')" >> $B/rl_3/loop.log
