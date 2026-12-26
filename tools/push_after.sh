#!/usr/bin/env bash
# 等某個批次程序結束後自動推上 GitHub（過濾掉 evaluation/runs）。用法：push_after.sh <PID> <紀錄檔>
# 推送會用滿 CPU 壓縮，所以不和模擬同時做。
P=$1; LOG=$2; cd "$(dirname "$0")/.."
echo "$(date '+%m-%d %T') 等 $P 結束" >> "$LOG"
while kill -0 "$P" 2>/dev/null; do sleep 20; done
sleep 10
while pgrep -f '[i]saac_m8_house_d2.py|[s]tub_isaac_d2.py' > /dev/null; do sleep 20; done
echo "$(date '+%m-%d %T') 開始推送" >> "$LOG"
if env -u VIRTUAL_ENV PATH=$HOME/.local/bin:/usr/bin:/bin PUSH_TMP=$HOME/.cache/masterthesis_push nice -n 10 bash tools/push_filtered.sh >> "$LOG" 2>&1; then echo "$(date '+%m-%d %T') 推送成功" >> "$LOG"; else echo "$(date '+%m-%d %T') 推送失敗" >> "$LOG"; fi
