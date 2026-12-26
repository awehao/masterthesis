#!/usr/bin/env bash
# wait_new.sh <檔> <目前行數> <樣式>：等檔案多出一行符合樣式的就印出來結束（每 2 秒看一次；最多 25 分）
f=$1; n=$2; p=$3; for i in $(seq 750); do r=$(tail -n +$((n+1)) "$f" | grep -m1 -E "$p"); [ -n "$r" ] && { echo "$r" | cut -c1-400; exit 0; }; sleep 2; done; echo "25 分沒有新的"
