#!/usr/bin/env bash
# 12/26 多車道平行跑快速模擬。用法：stub_par.sh <輸出資料夾> <工作清單檔> <車道數> [共用 KEY=VAL ...]
# 工作清單一行一趟：<TAG> <種子> <組> [KEY=VAL ...]；空車道自己拿下一行。<輸出資料夾>/stop 存在 ⇒ 不再開新的。
# CPU：16 條執行緒平均分給各車道（同一顆實體核的兩條執行緒給同一車道）；第 15 條留給雜事時設 KEEP=1。
OUT=$1; JOBS=$2; NL=$3; shift 3
M=/home/howardchen/masterthesis; mkdir -p "$OUT"; IDX=$OUT/.next; LOG=$OUT/par.log; echo 0 > "$IDX"
echo "$(date '+%m-%d %T') 開始：$(grep -c . "$JOBS") 趟、$NL 車道" >> "$LOG"
next() { exec 8> "$IDX.lock"; flock 8; i=$(cat "$IDX"); echo $((i + 1)) > "$IDX"; flock -u 8; sed -n "$((i + 1))p" "$JOBS"; }
lane() {
  local L=$1; shift; local c="" k n=$((8 / NL)); [ $n -lt 1 ] && n=1
  for k in $(seq 0 $((n - 1))); do local p=$(( (L * n + k) % 8 )); c="$c,$p,$((p + 8))"; done
  [ $NL -eq 1 ] && c=""                                                # 單車道＝原本的分工
  sleep $((L * ${GAP:-4}))                                             # 錯開啟動
  while :; do
    [ -f "$OUT/stop" ] && { echo "$(date +%T) 車道 $L 停" >> "$LOG"; break; }
    local J; J=$(next); [ -z "$J" ] && break
    set -- $J; local T=$1 S=$2 G=$3; shift 3
    LANE_CPUS=${c#,} bash $M/evaluation/b_weight/stub_lane.sh "$L" "$OUT" "$T" "$S" "$G" "${COM[@]}" "$@" >> "$OUT/lane$L.log" 2>&1
    echo "$(date +%T) 車道 $L $(tail -1 "$OUT/lane$L.log" | cut -d' ' -f3-)" >> "$LOG"
  done
}
COM=("$@")
for L in $(seq 0 $((NL - 1))); do lane "$L" & done
wait; echo "$(date '+%m-%d %T') 全部完成" >> "$LOG"
