#!/usr/bin/env bash
# lane.sh <車道> <清單>…：依序跑幾份清單（檔名 push* 用推抽屜的測試檔）；先等同車道的前一批結束
S=/tmp/claude-1000/s/234175212920/scratchpad; L=$1; shift
while pgrep -f "[/]full_lane.sh $L |[/]full_lane_push.sh $L |[/]l$L.sh" > /dev/null; do sleep 1; done
for q in "$@"; do case $q in push*) bash $S/new_reach/full_lane_push.sh $L $S/new_reach/seg/$q;; *) bash $S/new_reach/full_lane.sh $L $S/new_reach/seg/$q;; esac; done
