#!/usr/bin/env bash
# eq.sh <name> <ctrl file> <layout> <rank> [KEY=VAL…]: one offline cylinder pick with the given controller file; trace saved for comparison
S=/tmp/claude-1000/s/234175212920/scratchpad; N=$1; F=$2; I=$3; K=$4; shift 4
for a in "$@"; do export "$a"; done
export CFG=C21 TSIM=26 DIV_REPLAN=1 DIV_TMP=$S/final/eq/tmp_$N DIV_PY=$S/div/one.py PYTHONPATH=$S/new_reach/hook NEW_MODS=door_pick_ctrl=$F; mkdir -p $DIV_TMP
bash $S/div/div_any.sh $I $K $S/final/eq/$N.npz > $S/final/eq/$N.txt 2>&1; tail -1 $S/final/eq/$N.txt | cut -c1-200
