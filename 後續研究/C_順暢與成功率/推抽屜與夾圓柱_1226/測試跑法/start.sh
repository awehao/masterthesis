#!/usr/bin/env bash
# start.sh <車道> <清單>：整趟快速模擬，用 v3 測試檔
S=/tmp/claude-1000/s/234175212920/scratchpad; L=$1; Q=$2
export PYTHONPATH=$S/new_reach/hook NEW_MODS=door_close_ctrl=$S/v3/door_close_ctrl.py,door_drawer_ctrl=$S/v3/door_drawer_ctrl.py,drawer_push=$S/v3/drawer_push.py
while pgrep -f "[/]lane_live.sh $L " > /dev/null; do sleep 1; done
exec bash $S/new_reach/lane_live.sh $L $S/new_reach/seg/$Q
