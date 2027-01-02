#!/usr/bin/env bash
# 途經點重看＋站位旁停住就直接開去（PICK_VIA_NOW=1 PICK_STUCK=3,0.05,0.9）6 種。標準在 ../README.md。跑過的會略過；停：touch 本資料夾的 stop。
# 用法：systemd-run --user --scope --unit=ammr-stuck --collect bash 跑.sh
cd /home/howardchen/masterthesis; D=$PWD/後續研究/F_拉開差距的任務/拉近站位卡在箱子_0102/isaac_站位旁; n=0; bad=0; MAX=99999
while read -r line; do
  [ -z "$line" ] && continue; [ -f "$D/stop" ] && { echo "$(date '+%m-%d %T') 停" >> "$D/進度.log"; break; }
  m=on; set -- $line; O=$D; mkdir -p "$O"
  grep -q "\"group\": \"$2\", \"seed\": $1," "$O/isaac.jsonl" 2>/dev/null && continue
  [ "$n" -ge "$MAX" ] && break; n=$((n + 1)); echo "$line" > "$O/這趟.txt"
  env -u VIRTUAL_ENV PATH=/usr/local/bin:/usr/bin:/bin bash evaluation/b_weight/isaac_par.sh "$O" "$O/這趟.txt" 1 >> "$O/par.out" 2>&1 < /dev/null
  echo "$(date '+%m-%d %T') $m $1 $(grep "\"seed\": $1," "$O/isaac.jsonl" 2>/dev/null | tail -1 | grep -o '"verdict": "[^"]*"')" >> "$D/進度.log"
  if grep -q "\"group\": \"$2\", \"seed\": $1," "$O/isaac.jsonl" 2>/dev/null; then bad=0; else bad=$((bad + 1)); fi   # 12/31：連續 3 趟沒啟動就停，不空轉
  [ "$bad" -ge 3 ] && { echo "$(date '+%m-%d %T') 連續 3 趟沒啟動，停下來查" >> "$D/進度.log"; break; }
done < "$D/清單.txt"
echo "$(date '+%m-%d %T') 這輪結束（$n 趟）" >> "$D/進度.log"
