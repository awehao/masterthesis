#!/usr/bin/env bash
# 12/18：rl_4 第二階段（行人）：從 v99 接續；抓取固定原選位＋原速，RL 只決定放盒／收臂；茶几／邊桌 A × 有無行人（t0 35–80 均勻），評估含固定行人情境
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/rl_4s2
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl4_loop.py $O --episodes ${1:-120} >> $O/loop.log 2>&1
echo "rl4s2 loop exited $(date '+%m-%d %H:%M:%S')" >> $O/loop.log
