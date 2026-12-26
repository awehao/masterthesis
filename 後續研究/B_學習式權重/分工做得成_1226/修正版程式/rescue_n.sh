#!/usr/bin/env bash
# rescue.sh <out.jsonl> <layout> <tag> <reach weights kq,kb,ka,kw,ks>: same settings as the present new version, only the reach weights differ
M=/home/howardchen/masterthesis; H=$M/evaluation/b_weight; S=/tmp/claude-1000/s/234175212920/scratchpad/div; cd $M/evaluation
set -a; . $M/mission/config/task.env; . $M/mission/config/candidate_b_weight2.env; set +a
read -r -a X <<< "$(grep -m1 "^ *C20) ARGS=(" $H/mission_one.sh | sed -e 's/^[^(]*(//' -e 's/).*//' -e 's/PRESET=[^ ]* *//' -e 's/"//g')"
for k in "${!X[@]}"; do case ${X[$k]} in B_W_POLICY=*) X[$k]="$(echo "${X[$k]}" | sed "s/reach=[^;]*;/reach=$4;/")";; esac; done
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PASS_POOL=0 TSIM=26 NEW_CTRL=/tmp/claude-1000/s/234175212920/scratchpad/new_reach/door_pick_ctrl.py PICK_REACH_CLEAR=${PICK_REACH_CLEAR:-0.40} DIV_TMP=$S/learn/rs_$3_$2 "${X[@]}" nice -n 15 /usr/bin/python3 -W ignore $S/rescue_n.py "$1" "$2" "$3" > $S/learn/rs_$3_$2.log 2>&1
