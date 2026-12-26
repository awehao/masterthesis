#!/usr/bin/env bash
# run_c.sh <名稱> <設定組> <控制器> <同時幾個> <格局…>：隨機格局、抓取後的路線同正式系統（續走點）；停：touch first/stop_c
F=/tmp/claude-1000/s/234175212920/scratchpad/div/first; export NM=$1 CFG=$2 CT=$3; P=$4; shift 4
export TSIM=26 DIV_REPLAN=1 DIV_PY=$F/collect_carrot.py PYTHONPATH=/tmp/claude-1000/s/234175212920/scratchpad/sup/hook NEW_CTRL=$CT; mkdir -p $F/scenes_$NM
one() { F=/tmp/claude-1000/s/234175212920/scratchpad/div/first; [ -f $F/stop_c ] && return 0; O=$F/$NM.jsonl; grep -q "^{\"i\": $1, \"meta\"" "$O" 2>/dev/null && return 0
  while [ $(cat /sys/class/hwmon/hwmon2/temp1_input) -gt 86000 ]; do sleep 3; done
  DIV_DUMP=$F/scenes_$NM/Z_$1.npz DIV_TMP=$F/scenes_$NM bash /tmp/claude-1000/s/234175212920/scratchpad/div/div_any.sh collect "$O" "$1" > "$F/scenes_$NM/log_$1.txt" 2>&1 || echo "$(date +%T) $NM $1 failed" >> $F/err.txt; }
export -f one; printf '%s\n' "$@" | xargs -P $P -I{} bash -c 'one {}'
