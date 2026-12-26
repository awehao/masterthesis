#!/usr/bin/env bash
# collect_n.sh <out.jsonl> <list> <P>: resumable collection with the fixed controller copy
O=$1; L=$2; P=$3; export TSIM=26 DIV_REPLAN=1 PICK_REACH_CLEAR=${PICK_REACH_CLEAR:-0.48} NEW_CTRL=/tmp/claude-1000/s/234175212920/scratchpad/new_reach/door_pick_ctrl.py DIV_PY=/tmp/claude-1000/s/234175212920/scratchpad/div/collect_n.py DIV_TMP=/tmp/claude-1000/s/234175212920/scratchpad/div/learn/scenes_n
one() { [ -f "${1%.jsonl}.stop" ] && return 0; grep -q "^{\"i\": $2, \"meta\"" "$1" 2>/dev/null && return 0; bash /tmp/claude-1000/s/234175212920/scratchpad/div/div_any.sh collect "$1" "$2" > "$DIV_TMP/log_$2.txt" 2>&1 || echo "$(date +%T) $2 failed: $(tail -1 "$DIV_TMP/log_$2.txt" | cut -c1-200)" >> "${1%.jsonl}.err"; }
export -f one; mkdir -p "$DIV_TMP"; xargs -a "$L" -P "$P" -I{} bash -c 'one "$0" "$1"' "$O" {}
