#!/usr/bin/env bash
# start_live.sh <車道> <清單>：快速模擬，用「邊走邊更新」的副本
S=/tmp/claude-1000/s/234175212920/scratchpad; L=$1; Q=$2; V=$S/live
export PYTHONPATH=$S/sup/hook NEW_CTRL=$V/door_pick_ctrl.py NEW_MODS=cyl_reach_map=$S/lead/cyl_reach_map.py,door_ahead_exec=$V/door_ahead_exec.py NEW_MAIN=b_d2_node.py=$V/b_d2_node.py,stub_isaac_d2.py=$V/stub_isaac_d2.py,world_d2_node.py=$V/world_d2_node.py
while pgrep -f "[/]lane_live.sh $L " > /dev/null; do sleep 1; done
exec bash $S/new_reach/lane_live.sh $L $S/new_reach/seg/$Q
