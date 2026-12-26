#!/usr/bin/env bash
# start.sh <車道> <清單>：快速模擬，邊走邊更新（圓柱＋抽屜把手）的副本
S=/tmp/claude-1000/s/234175212920/scratchpad; L=$1; Q=$2; V=$S/live2
export PYTHONPATH=$S/sup/hook NEW_CTRL=$V/door_pick_ctrl.py NEW_MODS=door_ahead_exec=$V/door_ahead_exec.py,door_drawer_ctrl=$V/door_drawer_ctrl.py NEW_MAIN=b_d2_node.py=$V/b_d2_node.py,stub_isaac_d2.py=$V/stub_isaac_d2.py,world_d2_node.py=$V/world_d2_node.py
while pgrep -f "[/]lane_live.sh $L " > /dev/null; do sleep 1; done
exec bash $S/new_reach/lane_live.sh $L $S/new_reach/seg/$Q
