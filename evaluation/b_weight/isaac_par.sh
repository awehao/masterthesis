#!/usr/bin/env bash
# 12/26 Isaac 多車道（最多兩個）平行跑。用法：isaac_par.sh <輸出資料夾> <工作清單檔> [車道數=2] [共用 KEY=VAL ...]
# 工作清單一行一趟：<種子> <組> [LAY=B] [KEY=VAL ...]；空車道自己拿下一行；<輸出資料夾>/stop 存在 ⇒ 不再開新的；同組同種子同格局已有結果 ⇒ 略過。
OUT=$1; JOBS=$2; NL=${3:-2}; shift 3; COM=("$@")
M=/home/howardchen/masterthesis; mkdir -p "$OUT"; IDX=$OUT/.next; LOG=$OUT/par.log; echo 0 > "$IDX"
CPUS=(); [ "$NL" = 2 ] && CPUS=(0,8,1,9,2,10,3,11 4,12,5,13,6,14,7,15)   # 單車道＝run_d2_isaac.sh 原本的分工
echo "$(date '+%m-%d %T') 開始：$(grep -c . "$JOBS") 趟、$NL 車道" >> "$LOG"
next() { exec 8> "$IDX.lock"; flock 8; i=$(cat "$IDX"); echo $((i + 1)) > "$IDX"; flock -u 8; sed -n "$((i + 1))p" "$JOBS"; }
lane() {
  local L=$1 J; sleep $((L * 25))                                     # 錯開啟動（載入場景時最吃 CPU 與記憶體）
  while :; do
    [ -f "$OUT/stop" ] && { echo "$(date +%T) 車道 $L 停" >> "$LOG"; break; }
    [ "$(df -BG --output=avail / | tail -1 | tr -dc 0-9)" -lt 15 ] && { echo "$(date +%T) 硬碟剩不到 15 GB，停" >> "$LOG"; break; }
    J=$(next); [ -z "$J" ] && break
    set -- $J; local S=$1 G=$2 LY=A; shift 2; for kv in "$@"; do [ "$kv" = LAY=B ] && LY=B; done
    grep "\"group\": \"$G\", \"seed\": $S," "$OUT/isaac.jsonl" 2>/dev/null | grep -q "\"lay\": \"$LY\"" && { echo "$(date +%T) $G 格局 $LY 種子 $S 已有，略過" >> "$LOG"; continue; }
    LANE_CPUS=${CPUS[$L]:-} bash $M/evaluation/b_weight/isaac_lane.sh "$L" "$OUT" "$S" "$G" "${COM[@]}" "$@" >> "$OUT/lane$L.log" 2>&1
    echo "$(date +%T) 車道 $L $(tail -2 "$OUT/lane$L.log" | tr '\n' ' ' | cut -c1-300)" >> "$LOG"
  done
}
for L in $(seq 0 $((NL - 1))); do lane "$L" & done
wait; echo "$(date '+%m-%d %T') 全部完成" >> "$LOG"
