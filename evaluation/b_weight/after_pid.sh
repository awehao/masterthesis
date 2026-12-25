#!/usr/bin/env bash
# 等某個程序結束後再執行指令（避免 pgrep 樣式比對到自己）。用法：after_pid.sh <PID> <指令...>
P=$1; shift
while kill -0 "$P" 2>/dev/null; do sleep 5; done
exec "$@"
