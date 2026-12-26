#!/usr/bin/env bash
# 四種導航方法在沒人看過的路線上一次跑完（12/26）：條件同 run_n1_batch.sh，平行車道同 run_gz_par.sh。
# 為什麼要有這一批：論文那 60 條裡，45 條沿用本研究方法第一次就到達的結果、15 條是沒到達後調簡單再跑，對本研究方法有利（見 results/plan1127/N1_決策紀錄.md 12/26）。
#   這一批的路線先產生好（種子 21–40、原難度），跑完前不看結果、不改路線、失敗照算；系統啟動失敗才重來。
# 用法：run_gz4.sh <批次名> <布局,...> <種子起> <種子迄> <組別,...> [車道數=6]
#   組別 mppi／dwb／rpp＝Nav2 的三個基線；其他＝本研究方法，環境變數見 gz_cfg.txt（A＝原本、TPA＝新版）
# FASTDDS_BUILTIN_TRANSPORTS=UDPv4：共用記憶體傳輸的資料埠（7000 起）是整台機器共用的，多車道會互搶而丟訊息（12/25 avgz1：7 次啟動失敗 6 次；11/27 n1hardpilot 同型）。
# GZ_IP=127.0.0.1：gz 的多播走五張網卡，多車道會塞爆 UDP 緩衝，物件生成服務逾時 ⇒ 啟動失敗；只走本機後 100 趟重試 6 次。
# 結果：results/<批次>/<布局>_crossing_k<種子>_<組別>.csv；停止：touch results/<批次>/stop
cd "$(dirname "$0")/../.."
WS=$PWD
B=$1; IFS=, read -ra LAYS <<< "$2"; K0=$3; K1=$4; IFS=, read -ra CFGS <<< "$5"; NL=${6:-6}
D=$WS/evaluation/experiments/n1_scenarios_fresh; R=$WS/evaluation/results/$B; L=$WS/evaluation/logs/$B
mkdir -p "$R" "$L"; LOG=$R/$B.log
source /opt/ros/jazzy/setup.bash; source install/setup.bash
set -u
CFGF=$R/gz_cfg.txt; cp evaluation/avoid_bench/gz_cfg.txt "$CFGF"                # 批次開始時凍結組別設定
cfg_env() { awk -v c="$1" '$1==c {$1=""; print; f=1} END{if(!f) exit 3}' "$CFGF"; }
base_m() { case "$1" in mppi|dwb|rpp) return 0;; *) return 1;; esac; }
for c in "${CFGS[@]}"; do base_m "$c" || cfg_env "$c" > /dev/null || { echo "沒有組別 $c" | tee -a "$LOG"; exit 1; }; done
echo "$(date +%F_%T) batch $B layouts=${LAYS[*]} seeds=$K0-$K1 cfgs=${CFGS[*]} lanes=$NL git=$(git rev-parse --short HEAD) yt=$(sha256sum evaluation/yield_topo.py | cut -c1-10)" >> "$LOG"
CASES=()
for K in $(seq "$K0" "$K1"); do for LY in "${LAYS[@]}"; do for c in $(python3 -c "import random,sys,zlib;m=sys.argv[2:];random.Random(zlib.crc32(sys.argv[1].encode())).shuffle(m);print(*m)" "$LY|$K" "${CFGS[@]}"); do CASES+=("$LY $K $c"); done; done; done
echo "$(date +%T) cases=${#CASES[@]}" >> "$LOG"
lane_kill() {   # 只收環境變數含本車道 GZ_PARTITION 的程序
  local tag="GZ_PARTITION=avlane$1" p sig
  for sig in INT KILL; do
    for p in $(pgrep -u "$(id -u)"); do
      [ "$p" = "$$" ] && continue
      tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "$tag" && kill -$sig "$p" 2>/dev/null
    done
    sleep 2
  done
}
run_case() {   # $1 車道 $2 布局 $3 種子 $4 組別
  local LN=$1 LY=$2 K=$3 CF=$4 TRY OUT RES pid F
  F=$D/${LY}_crossing_k${K}.yaml; [ -s "$F" ] || { echo "$(date +%T) 沒有情境 $F" >> "$LOG"; return 1; }
  local ME=gmpc_scan; local -a EX=()
  if base_m "$CF"; then ME=$CF; else read -ra EX <<< "HEADING=1 GMPC_TASK=1 NAV_YIELD=1 D2_YIELD_SIDE=1 YS_PRED=1 M8_MAP=$LY $(cfg_env "$CF")"; fi
  [ -s "$R/${LY}_crossing_k${K}_${CF}.csv" ] && return 0                         # 接續：已有結果就跳過
  for TRY in 1 2 3; do
    OUT=$L/${LY}_crossing_k${K}_${CF}_t${TRY}.out
    setsid env ROS_DOMAIN_ID=$((70 + LN)) GZ_PARTITION=avlane${LN} FASTDDS_BUILTIN_TRANSPORTS=UDPv4 GZ_IP=127.0.0.1 PAR_SAFE=1 PAR_ID=$((10 + LN)) \
      POSES_CSV=$WS/evaluation/results/n1fresh_poses_${LY}.csv BIGARENA=1 SCENE=$LY TRAJ=bigarena_traffic GUI=0 SEED_FIRST=$K \
      SHIELD=1 GUARD=1 NAV_VMAX=0.26 AMMR_OBSTACLE_MODE=scheduled AMMR_TRAJ_FILE=$F \
      "${EX[@]}" \
      TAG_SUFFIX=_${B}_${CF}_${LY}_crossing_k${K}_t${TRY} OUT_CSV=$R/${LY}_crossing_k${K}_${CF}.csv \
      timeout 700 ./evaluation/run_omnibot_dynamic.sh 1 200 0 0 "$ME" > "$OUT" 2>&1 < /dev/null &
    pid=$!
    wait $pid
    pkill -INT -s $pid 2>/dev/null; sleep 2; pkill -KILL -s $pid 2>/dev/null
    lane_kill "$LN"
    RES=$(grep -E 'goal reached|cap hit|skipping' "$OUT" | tail -1 | sed 's/^\[[0-9:]*\] *//')
    echo "$(date +%T) L$LN $LY k$K $CF try$TRY : ${RES:-no_result}" >> "$LOG"
    case "$RES" in *skipping*|"") sleep 8; continue;; esac
    break
  done
  sleep 3
}
lane() {
  local LN=$1 i c
  sleep $((LN * 25))
  for i in "${!CASES[@]}"; do
    [ $((i % NL)) -eq "$LN" ] || continue
    [ -f "$R/stop" ] && break
    c=(${CASES[$i]}); run_case "$LN" "${c[0]}" "${c[1]}" "${c[2]}"
  done
  echo "$(date +%T) lane $LN done" >> "$LOG"
}
for LN in $(seq 0 $((NL - 1))); do lane "$LN" & done
wait
echo "$(date +%F_%T) BATCH DONE $B" >> "$LOG"
