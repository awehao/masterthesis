#!/usr/bin/env bash
# 用法見 arm_isaac.py 開頭。
M=/home/howardchen/masterthesis; A=$(realpath "${1%%,*}"); cd $M; set -a; . mission/config/task.env; set +a
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 PYTHONPATH=$M/src/ammr_wholebody_mpc ${CPU:+taskset -c $CPU} nice -n ${NICE:-10} /usr/bin/python3 -W ignore evaluation/b_weight/arm_isaac.py "$A" "${@:2}"
