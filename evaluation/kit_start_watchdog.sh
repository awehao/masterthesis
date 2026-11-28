#!/usr/bin/env bash
# Isaac 啟動卡住看門狗（11/29 00:55；W1 第 266／268／271 趟：sim.log 停在 "#EARLY r4"、kit 未載入任何擴充、無 kit 日誌，
# 守護要等 /clock 8.6 分鐘才結束）。獨立程序、不改凍結檔：最新一趟 sim.pid 出現後 90 s 內 sim.log 沒有任何 "[ext:" 行 ⇒ SIGTERM 該模擬器
# （同守護自己的處置），讓守護立刻收尾（rc 72），失敗格由 run_w1_fill.sh 補跑。正常趟 kit 擴充在 sim.pid 後 1–2 s 內就開始載入。
cd "$(dirname "$0")/.."
LOG=evaluation/results/kit_start_watchdog.log
declare -A DONE
echo "$(date +%F_%T) watchdog start" >> "$LOG"
while true; do
  D=$(ls -td evaluation/runs/m8house_d2_unified_* 2>/dev/null | head -1)
  if [ -n "$D" ] && [ -f "$D/sim.pid" ] && [ -z "${DONE[$D]}" ]; then
    P=$(cat "$D/sim.pid" 2>/dev/null); AGE=$(( $(date +%s) - $(stat -c %Y "$D/sim.pid") ))
    if grep -q "\[ext:" "$D/sim.log" 2>/dev/null; then
      DONE[$D]=ok
    elif [ "$AGE" -ge 90 ] && [ -n "$P" ] && kill -0 "$P" 2>/dev/null; then
      echo "$(date +%T) $D：sim.pid 後 ${AGE}s 仍無 kit 擴充載入 ⇒ SIGTERM $P" >> "$LOG"
      kill -TERM "$P"; DONE[$D]=killed
    elif [ "$AGE" -ge 600 ]; then
      DONE[$D]=stale
    fi
  fi
  sleep 10
done
