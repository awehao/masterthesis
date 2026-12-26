#!/usr/bin/env bash
# 12/26 一個車道跑一趟 Isaac 完整任務（世界等控制器＋平行啟動；兩個車道可同時跑，各用自己的 ROS domain、鎖、CPU）。
# 用法：isaac_lane.sh <車道 0|1> <輸出資料夾> <種子> <組> [LAY=B] [KEY=VAL ...]      組的定義讀 mission_one.sh 同一行
# 一趟＝登錄（趟號自動）→ 守護（92 °C 中止）→ run_d2_isaac.sh（FAST_START）→ 結果一行加到 <輸出資料夾>/isaac.jsonl；啟動階段失敗自動重跑一次。
L=$1; OUT=$2; SD=$3; K=$4; shift 4
source /home/howardchen/masterthesis/mission/launch/_env.sh; cd "$WS"; mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd); LAY=A
ARGS=(); eval "$(grep -E "^  $K\) ARGS=" evaluation/b_weight/mission_one.sh | sed -E 's/^  [A-Za-z0-9]+\) //; s/;;.*$//')"
[ "$K" != O ] && [ ${#ARGS[@]} -eq 0 ] && { echo "找不到組 $K"; exit 1; }
for kv in "$@"; do
  [ "$kv" = LAY=B ] && { LAY=B; ARGS+=(M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b START=2.9,-4.1,1.5708 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6); }
done
export LANE=$L
for TRY in 1 2; do
  exec 6> "${XDG_RUNTIME_DIR:-/tmp}/masterthesis-isaac-$(id -u).lane$L.lock"; flock -w 60 6; exec 6>&-   # 上一趟的子程序還握著 Isaac 鎖一兩秒；等放開再起跑（12/26 第 632–634、636 趟 0 秒被拒）
  for i in $(seq 40); do [ "$(cat /sys/class/hwmon/hwmon2/temp1_input)" -lt ${START_MAX_MC:-60000} ] && break; sleep 1; done   # 載入場景那幾秒會衝到約 91 °C（92 就中止）⇒ 先降到 60 °C 以下再起跑，最多等 40 s
  exec 7> "${XDG_RUNTIME_DIR:-/tmp}/isaac_number.lock"; flock 7       # 趟號一次一個車道拿
  N=$(( $(ls -d evaluation/runs/m8house_d2_unified_* evaluation/experiments/20261119_m8_house_d2_unified*_registration.json | grep -oE 'unified_?[0-9]+' | tr -dc '0-9\n' | sort -n | tail -1) + 1 ))
  bash mission/launch/register_isaac.sh $N "${REG_TAG:-c19B_s2}" "加速版 $K 格局 $LAY 種子 $SD" "CYL_SEED=$SD ${ARGS[*]} $*" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) $N 登錄失敗"; exit 1; }
  flock -u 7
  bash mission/tools/clean_carb_shm.sh > /dev/null 2>&1
  W0=$(date +%s); echo "$(date +%T) 車道 $L 第 $N 趟 $K 格局 $LAY 種子 $SD 開始"
  (
    load_env task.env isaac.env fast_isaac.env
    apply_overrides CYL_SEED=$SD "${ARGS[@]}" "$@"
    [ -n "$B_PICK_RETURN" ] || export B_PICK_RETURN="$START"
    export RUN_ID=m8house_d2_unified_$N FREEZE=evaluation/experiments/20261119_m8_house_d2_unified${N}_freeze.sha256 ROS_DOMAIN_ID=$((70 + L)) ROS_LOCALHOST_ONLY=1 MEM_MAX=${MEM_MAX:-13G}
    [ -n "${LANE_CPUS:-}" ] && export ISAAC_CPUS=$LANE_CPUS NAV_CPUS=$LANE_CPUS SUP_CPUS=$LANE_CPUS WORLD_CPUS=$LANE_CPUS B_PLANNER_CPUS=$LANE_CPUS
    exec setsid bash evaluation/run_guarded_v3.sh > "$MISSION/logs/isaac_$N.out" 2>&1 < /dev/null
  )
  echo "rc=$?" >> "$MISSION/logs/isaac_$N.out"
  env -u VIRTUAL_ENV PATH=/usr/bin:/bin nice -n 10 /usr/bin/python3 evaluation/b_weight/isaac_row.py $N "$K" $SD "$OUT/isaac.jsonl" lay=$LAY total_wall_s=$(( $(date +%s) - W0 )); RC=$?
  echo "$(date +%T) 車道 $L 第 $N 趟結束，整趟牆鐘 $(( $(date +%s) - W0 )) s"
  [ $RC = 3 ] || break
done
