#!/usr/bin/env bash
# 天花板測試（coord_ceiling.py）：載入完整任務設定＋新版設定後執行。用法見 coord_ceiling.py 開頭。
M=/home/howardchen/masterthesis; cd $M/evaluation; set -a; . $M/mission/config/task.env; . $M/mission/config/candidate_b_weight2.env; set +a
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PASS_POOL=0 PICK_SOFT_T=1.0 DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 DR_JBLEND=1 PICK_EARLY=1 ${CPU:+taskset -c $CPU} nice -n ${NICE:-10} /usr/bin/python3 $M/evaluation/b_weight/coord_ceiling.py "$@"
