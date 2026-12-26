#!/usr/bin/env bash
# envrun.sh <py> args…: offline script with the test copies and the mission settings
S=/tmp/claude-1000/s/234175212920/scratchpad; cd /home/howardchen/masterthesis
M=door_pick_ctrl=$S/final/door_pick_ctrl.py,door_drawer_ctrl=$S/push/new/${DRV:-drawer_v2.py},door_ahead_exec=$S/push/new/ahead_v1.py,drawer_push=$S/push/new/drawer_push.py,door_sweep_pool=$S/push/new/pool_v1.py,door_pass_ctrl=$S/push/new/pass_v1.py,drawer_reach=$S/push/new/reach_v1.py,door_close_ctrl=$S/push/new/close_v1.py
[ -n "$OLD" ] && M=""
set -a; . mission/config/task.env; . mission/config/candidate_b_weight2.env; DR_PUSH_CLOSE=${DR_PUSH_CLOSE:-1}; set +a; cd evaluation
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONPATH=$S/new_reach/hook NEW_MODS=$M timeout ${TO:-55} /usr/bin/python3 "$@"
