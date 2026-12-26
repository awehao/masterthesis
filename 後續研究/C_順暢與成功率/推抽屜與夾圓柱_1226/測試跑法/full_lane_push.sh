#!/usr/bin/env bash
# 推抽屜測試版：同 full_lane.sh，換測試檔
S=/tmp/claude-1000/s/234175212920/scratchpad
export MODS=door_pick_ctrl=$S/new_reach/ctrl_v6.py,door_drawer_ctrl=$S/push/new/drawer_v1.py,door_ahead_exec=$S/push/new/ahead_v1.py,drawer_push=$S/push/new/drawer_push.py LAUNCH=$S/push/stub_lane_p.sh
exec bash $S/new_reach/full_lane.sh "$@"
