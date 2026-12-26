#!/usr/bin/env bash
# 等目前兩條車道各自做完 ⇒ 車道 1 測推抽屜、車道 0 接著跑整趟清單
S=/tmp/claude-1000/s/234175212920/scratchpad
( while pgrep -f "[f]ull_lane.sh 1 $S/new_reach/seg/full1" > /dev/null; do sleep 2; done; exec bash $S/new_reach/full_lane_push.sh 1 $S/new_reach/seg/push1 ) &
( while pgrep -f "[f]ull_lane.sh 0 $S/new_reach/seg/full1" > /dev/null; do sleep 2; done; while pgrep -f "[f]ull_lane.sh 1 $S/new_reach/seg/full1" > /dev/null; do sleep 2; done; rm -f $S/new_reach/seg/full1.stop; exec bash $S/new_reach/full_lane.sh 0 $S/new_reach/seg/full1 ) &
wait
