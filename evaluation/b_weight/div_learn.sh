#!/usr/bin/env bash
# 收「每種分工在每種格局做不做得成」的資料（div_learn.py collect），一種格局一個程序；已經有的格局略過，中斷後同一行重跑即可接續。
# 用法：div_learn.sh <輸出.jsonl 絕對路徑> <編號清單檔> <同時幾個>      要停：在輸出旁邊建立 stop 檔（跑完手上的就停）
O=$1; L=$2; P=$3; H=/home/howardchen/masterthesis/evaluation/b_weight; export TSIM=${TSIM:-26} DIV_PY=div_learn.py DIV_TMP=${DIV_TMP:-/tmp/div_scenes}
one() {
  [ -f "$(dirname "$1")/stop" ] && return 0
  grep -q "^{\"i\": $2, \"meta\"" "$1" 2>/dev/null && return 0
  bash /home/howardchen/masterthesis/evaluation/b_weight/div.sh collect "$1" "$2" > "$DIV_TMP/log_$2.txt" 2>&1 || echo "$(date +%T) 格局 $2 失敗：$(tail -1 "$DIV_TMP/log_$2.txt" | cut -c1-200)" >> "${1%.jsonl}.err"
}
export -f one; mkdir -p "$DIV_TMP"; xargs -a "$L" -P "$P" -I{} bash -c 'one "$0" "$1"' "$O" {}
