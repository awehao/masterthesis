#!/usr/bin/env bash
# 12/26 一個車道跑一趟快速模擬（世界等控制器＋快速啟動；車道之間用 ROS domain 與 cgroup 隔離，可以好幾個車道同時跑）。
# 用法：stub_lane.sh <車道 0–9> <輸出資料夾> <TAG> <種子> <組> [KEY=VAL ...]      組的定義讀 mission_one.sh 同一行
# 車道的 CPU 由 LANE_CPUS 指定（逗號分隔；未設＝單車道的原本分配）。結果：evaluation/results/motm_direct/d2/<TAG>*，評分一行加到 <輸出資料夾>/runs.jsonl
L=$1; OUT=$2; TAG=$3; SD=$4; K=$5; shift 5
source /home/howardchen/masterthesis/mission/launch/_env.sh; cd "$WS"; mkdir -p "$OUT"
ARGS=(); eval "$(grep -E "^  $K\) ARGS=" evaluation/b_weight/mission_one.sh | sed -E 's/^  [A-Za-z0-9]+\) //; s/;;.*$//')"
[ "$K" != O ] && [ ${#ARGS[@]} -eq 0 ] && { echo "找不到組 $K"; exit 1; }
for kv in "$@"; do                                                    # LAY=B＝格局 B（起點、家具、行人路線不同；同 isaac_ab.sh）
  [ "$kv" = LAY=B ] && ARGS+=(M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b D2_START=2.9,-4.1,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6)
done
load_env task.env stub.env fast_stub.env
apply_overrides CYL_SEED=$SD "${ARGS[@]}" "$@"
[ -n "$B_PICK_RETURN" ] || export B_PICK_RETURN="$(echo "$D2_START" | cut -d, -f1-3)"
export LANE=$L ROS_DOMAIN_ID=$((60 + L)) ROS_LOCALHOST_ONLY=1
if [ -n "${LANE_CPUS:-}" ]; then export WORLD_CPUS=$LANE_CPUS STUB_CPUS=$LANE_CPUS NAV_CPUS=$LANE_CPUS SUP_CPUS=$LANE_CPUS B_PLANNER_CPUS=$LANE_CPUS; fi
U=stublane$L; got=""
for TRY in 1 2; do
  T=$TAG; [ $TRY = 2 ] && T=${TAG}r
  P=$D2OUT/$T; export DOOR_QP_DUMP_DIR=${P}_qpfail
  systemctl --user stop $U.scope 2>/dev/null; systemctl --user reset-failed $U.scope 2>/dev/null
  W0=$(date +%s); echo "$(date +%T) 車道 $L $T 種子 $SD 組 $K 開始（速度上限 $D2_RTF）"
  systemd-run --user --scope -q --unit=$U -p MemoryMax=8G -p MemorySwapMax=0 -p TimeoutStopSec=6 bash evaluation/motm_dry/run_d2_stub_p.sh "evaluation/results/motm_direct/d2/$T" 900 > "$MISSION/logs/$T.out" 2>&1 < /dev/null &
  R=$!
  while kill -0 $R 2>/dev/null; do
    [ -f "${P}_stub.json" ] && [ -f "${P}_d2w.json" ] && [ -f "$P.json" ] && { sleep 1; got=$T; break; }
    [ $(( $(date +%s) - W0 )) -gt ${WALL_MAX:-1500} ] && { echo "$(date +%T) $T 超過 ${WALL_MAX:-1500} s，收掉"; break; }
    sleep 0.5
  done
  [ -z "$got" ] && [ -f "${P}_stub.json" ] && got=$T
  systemctl --user stop $U.scope 2>/dev/null; wait $R 2>/dev/null
  [ -n "$got" ] && break
  echo "$(date +%T) $T 沒有結果：$(tail -2 "$MISSION/logs/$T.out" | tr '\n' ' ')"
done
W=$(( $(date +%s) - W0 ))
[ -z "$got" ] && { echo "{\"tag\": \"$TAG\", \"ok\": false, \"why\": [\"no_result\"], \"wall_s\": $W}" >> "$OUT/runs.jsonl"; exit 0; }
env -u VIRTUAL_ENV PATH=/usr/bin:/bin nice -n 10 /usr/bin/python3 evaluation/b_weight/mission_score.py $got --append "$OUT/runs.jsonl" | cut -c1-400
echo "$(date +%T) 車道 $L $got 結束，整趟牆鐘 $W s"
