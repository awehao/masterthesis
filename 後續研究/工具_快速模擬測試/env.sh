#!/usr/bin/env bash
# env.sh <A|B> <py> args… : offline script with mission settings (C24) of that layout, installed files
M=/home/howardchen/masterthesis; cd $M/evaluation; Y=$1; shift; set -a; . $M/mission/config/task.env; . $M/mission/config/candidate_b_weight2.env; set +a
read -r -a X <<< "$(grep -m1 "^ *C24) ARGS=(" $M/evaluation/b_weight/mission_one.sh | sed -e 's/^[^(]*(//' -e 's/).*//' -e 's/PRESET=[^ ]* *//' -e 's/"//g')"
[ "$Y" = B ] && export M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b D2_START=2.9,-4.1,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PASS_POOL=0 "${X[@]}" nice -n 10 /usr/bin/python3 -W ignore "$@"
