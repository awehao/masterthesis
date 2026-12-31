#!/usr/bin/env bash
# 圓柱掃到箱子的修法驗證：照 清單.txt 一趟一趟跑 Isaac，hit／hitrl／arc 各自一個資料夾（<名稱>/isaac.jsonl）。跑過的會略過；停：touch 本資料夾的 stop。
# 用法：systemd-run --user --scope --unit=ammr-arc --collect env LIST=清單.txt bash 跑Isaac.sh [最多幾趟]
cd /home/howardchen/masterthesis; D=$PWD/後續研究/F_拉開差距的任務/圓柱掃到箱子_1231; MAX=${1:-99999}; n=0; bad=0
while read -r line; do
  [ -z "$line" ] && continue; [ -f "$D/stop" ] && { echo "$(date '+%m-%d %T') 停" >> "$D/Isaac.log"; break; }
  m=$(grep -o 'EXAM_AS=[a-z]*' <<<"$line"); m=${m#EXAM_AS=}; set -- $line; O=$D/$m; mkdir -p "$O"
  grep -q "\"group\": \"$2\", \"seed\": $1," "$O/isaac.jsonl" 2>/dev/null && continue
  [ "$n" -ge "$MAX" ] && break; n=$((n + 1)); echo "$line" > "$O/這趟.txt"
  env -u VIRTUAL_ENV PATH=/usr/local/bin:/usr/bin:/bin bash evaluation/b_weight/isaac_par.sh "$O" "$O/這趟.txt" 1 >> "$O/par.out" 2>&1 < /dev/null
  echo "$(date '+%m-%d %T') $m $1 $(grep "\"seed\": $1," "$O/isaac.jsonl" 2>/dev/null | tail -1 | grep -o '"verdict": "[^"]*"')" >> "$D/Isaac.log"
  if grep -q "\"group\": \"$2\", \"seed\": $1," "$O/isaac.jsonl" 2>/dev/null; then bad=0; else bad=$((bad + 1)); fi   # 12/31：連續 3 趟沒啟動就停，不空轉
  [ "$bad" -ge 3 ] && { echo "$(date '+%m-%d %T') 連續 3 趟沒啟動，停下來查" >> "$D/Isaac.log"; break; }
done < "$D/${LIST:-清單.txt}"
echo "$(date '+%m-%d %T') 這輪結束（$n 趟）" >> "$D/Isaac.log"
