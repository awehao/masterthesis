#!/usr/bin/env bash
# quiet watch of the Isaac batch (same as watch.sh) that ignores failures of the original version's runs already on the list; exits with one line when something needs attention
cd /home/howardchen/masterthesis; O="後續研究/C_順暢與成功率/isaac_1226_定案"; n0=$(wc -l < "$O/par.log"); hot=0
while :; do
  new=$(tail -n +$((n0+1)) "$O/par.log")
  f=$(echo "$new" | grep 'FAIL' | grep -v '啟動失敗，不計' | grep -v ' 趟 O ' ); [ -n "$f" ] && { echo "有一趟失敗：$(echo "$f" | tail -1 | cut -c1-230)"; break; }
  s=$(echo "$new" | grep -c '啟動失敗，不計'); [ "$s" -ge 2 ] && { echo "啟動失敗 $s 次"; break; }
  echo "$new" | grep -q '全部完成' && { echo "清單跑完一輪"; break; }
  t=$(cat /sys/class/hwmon/hwmon2/temp1_input); if [ "$t" -gt 89000 ]; then hot=$((hot+1)); [ $hot -ge 3 ] && { echo "CPU 持續 $((t/1000)) 度"; break; }; else hot=0; fi
  m=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); [ "$m" -lt 2500 ] && { echo "記憶體只剩 $m MB"; break; }
  pgrep -f '^bash .*masterthesis_push/chain[0-9][.]sh' > /dev/null || pgrep -f '^bash tools/push_after[.]sh' > /dev/null || { echo "排程程序不見了"; break; }
  r=$(ls -d evaluation/runs/m8house_d2_unified_[0-9]* | sort -t_ -k4 -n | tail -1); [ -f "$r/sim.log" ] && [ ! -f "$r/exit_code.txt" ] && a=$(( $(date +%s) - $(stat -c %Y "$r/sim.log") )) && [ "$a" -gt 300 ] && { echo "$r 的模擬紀錄 $a 秒沒動"; break; }
  sleep 20
done
date +%T
