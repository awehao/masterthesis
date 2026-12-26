#!/usr/bin/env bash
# one.sh <out dir> <A|B> <run> [KEY=VAL …] : offline reach with the real plans of that Isaac run (to the bin), saves the trajectory; test copy of the controller
S=/tmp/claude-1000/s/234175212920/scratchpad; M=/home/howardchen/masterthesis; cd $M; O=$1; Y=$2; R=$3; shift 3; mkdir -p "$O"
[ $Y = B ] && export LAY=B
export PYTHONPATH=$S/new_reach/hook:$M/evaluation/b_weight:$M/evaluation NEW_CTRL=${CT:-/tmp/claude-1000/s/234175212920/scratchpad/lead/door_pick_ctrl_v1.py}
AFTER=${AF:-1} TRAJ="$O" CFG=${CFG:-C24} EXTRA="$*" NICE=12 bash $S/lead/cyl_loop.sh one $R base > "$O/$R.txt" 2>&1
