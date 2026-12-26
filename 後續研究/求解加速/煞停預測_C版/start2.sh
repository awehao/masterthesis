#!/usr/bin/env bash
# 車道 0：C 版停止模擬的配對測試（只到開完門）；等前一份清單跑完
S=/tmp/claude-1000/s/234175212920/scratchpad; while pgrep -f "[/]lane_live.sh 0 " > /dev/null; do sleep 1; done
export PYTHONPATH=$S/sup/hook NEW_MODS=door_cstop=$S/cs/door_cstop.py,door_cstop_c=$S/cs/door_cstop_c.py
exec bash $S/new_reach/lane_live.sh 0 $S/new_reach/seg/cs2
