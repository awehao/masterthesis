#!/usr/bin/env bash
# 夾茶几圓柱的離線閉迴路（cyl_loop.py）：載入完整任務設定＋某一組（mission_one.sh 的組別，預設 C17；O＝原本）後執行；LAY=B＝格局 B 的趟。用法見 cyl_loop.py 開頭。
M=/home/howardchen/masterthesis; cd $M/evaluation; set -a; . $M/mission/config/task.env; [ "${CFG:=C17}" = O ] || . $M/mission/config/candidate_b_weight2.env; set +a
[ -z "$POL" ] || export B_W_POLICY="$POL"   # 另給一組分段權重（試驗用）
X=(); [ "$CFG" = O ] || read -r -a X <<< "$(grep -m1 "^ *$CFG) ARGS=(" $M/evaluation/b_weight/mission_one.sh | sed -e 's/^[^(]*(//' -e 's/).*//' -e 's/PRESET=[^ ]* *//' -e 's/"//g')"
[ "$LAY" = B ] && export M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b D2_START=2.9,-4.1,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6   # 格局 B
read -r -a Y <<< "$EXTRA"   # EXTRA="變數=值 …"：另外改的開關（蓋過任務設定）
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PASS_POOL=0 "${X[@]}" "${Y[@]}" ${CPU:+taskset -c $CPU} nice -n ${NICE:-10} /usr/bin/python3 -W ignore $M/evaluation/b_weight/cyl_loop.py "$@"
