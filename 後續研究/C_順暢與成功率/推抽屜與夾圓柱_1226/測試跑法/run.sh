#!/usr/bin/env bash
# offline script with the v3 test copies
S=/tmp/claude-1000/s/234175212920/scratchpad; cd /home/howardchen/masterthesis
M=door_close_ctrl=$S/v3/door_close_ctrl.py,door_drawer_ctrl=$S/v3/door_drawer_ctrl.py,drawer_push=$S/v3/drawer_push.py; [ -n "$MX" ] && M=$M,$MX
[ -n "$OLD" ] && M=""
set -a; . mission/config/task.env; . mission/config/candidate_b_weight2.env; DR_PUSH_CLOSE=${DR_PUSH_CLOSE:-1}; set +a; cd evaluation
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONPATH=$S/new_reach/hook NEW_MODS=$M timeout ${TO:-55} /usr/bin/python3 "$@"
