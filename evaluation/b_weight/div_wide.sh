#!/usr/bin/env bash
# 分工天花板測試第三版（div_wide.py）：放寬後的分工。用法：div_wide.sh batch <輸出.jsonl 絕對路徑> <起> <迄> <工作數> ／ report <輸出.jsonl> <現行規則的.jsonl>
H=/home/howardchen/masterthesis/evaluation/b_weight; export DIV_PY=div_wide.py
if [ "$1" = batch ]; then seq "$3" "$4" | xargs -P "$5" -I{} bash $H/div.sh run "$2" {}; exit; fi
if [ "$1" = list ]; then O=$2; P=$3; shift 3; printf '%s\n' "$@" | xargs -P "$P" -I{} bash $H/div.sh run "$O" {}; exit; fi
exec bash $H/div.sh "$@"
