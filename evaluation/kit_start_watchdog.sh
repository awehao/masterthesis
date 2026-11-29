#!/usr/bin/env bash
# Isaac 啟動卡住看門狗（11/29 00:55；W1 第 266／268／271 趟：sim.log 停在 "#EARLY r4"、kit 未載入任何擴充、無 kit 日誌，
# 守護要等 /clock 8.6 分鐘才結束）。獨立程序、不改凍結檔：最新一趟 sim.pid 出現後 90 s 內 sim.log 沒有任何 "[ext:" 行 ⇒ SIGTERM 該模擬器
# （同守護自己的處置），讓守護立刻收尾（rc 72），失敗格由 run_w1_fill.sh 補跑。正常趟 kit 擴充在 sim.pid 後 1–2 s 內就開始載入。
cd "$(dirname "$0")/.."
LOG=evaluation/results/kit_start_watchdog.log
declare -A DONE
T=0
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
  T=$((T + 1))
  if [ $((T % 60)) -eq 0 ]; then                                   # 每 10 分：URDF 匯入器每趟新建 omni_bot_manip_NNN，編號上限 999（11/29 第 276 趟 RuntimeError）⇒ 兩小時前的搬去封存（不刪）
    M=$(find evaluation/models/isaac_usd -maxdepth 1 -name "omni_bot_manip_*" -type d -mmin +120 | wc -l)
    if [ "$M" -gt 0 ]; then
      A=evaluation/models/isaac_usd_archive_$(date +%Y%m%d_%H%M); mkdir -p "$A"
      find evaluation/models/isaac_usd -maxdepth 1 -name "omni_bot_manip_*" -type d -mmin +120 -exec mv -t "$A" {} +
      echo "$(date +%T) 搬 $M 個舊 omni_bot_manip_* 到 $A" >> "$LOG"
    fi
  fi
  sleep 10
done
