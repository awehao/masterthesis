#!/usr/bin/env bash
S=/tmp/claude-1000/s/234175212920/scratchpad; Q=$S/new_reach/seg
bash $S/new_reach/full_lane_push.sh 0 $Q/push1a
exec bash $S/new_reach/full_lane.sh 0 $Q/full2
