#!/usr/bin/env bash
# D2 共同核心開門趟（主線修正 C；Codex 20261117_153710／154827）：導航（gmpc_wb 共同核心）→進走廊交權→W-GMPC 接近／抓持→綁定→全身 QP 開門。
#   控制伺服器＝evaluation/motm_dry/world_d2_node.py（D2_PLANT=isaac，D2_LENIENT=0：原 5 mm、鎖定預算、碰撞／超力／限位保護；150 ms 為非即時展示預算）
#   模擬器＝evaluation/isaac_m8_house_b_capture.py（物理依牆鐘固定 RTF、不等計算；偵測在啟動前 fork 的獨立程序）
#   導航＝omni_bot_dynamic.launch.py：同基準開關（NO_GZ BIGARENA SCENE=mission_house_m8 NO_TRAFFIC HEADING GUARD SHIELD）＋GMPC_TASK=1（任務擴充子類別：朝向、速度框、區域模式、預測發布）
#         ＋GMPC_CMD_TOPIC=cmd_vel_nav_raw（監督節點轉送到 /cmd_vel_nav；受控停止時送零）；導航參數未改
#   監督＝evaluation/motm_b/b_capture_node2.py（走廊、觀察、線上重算過渡、每拍完整停止核對、45 ms 牆鐘期限）
# 用法：RUN_ID=m8house_b_capture_1 ROS_DOMAIN_ID=76 FREEZE=<凍結清單> RUNNER=evaluation/run_b_capture.sh bash evaluation/run_guarded_v3.sh
#   START="x,y,yaw" ARM="六關節" SIM_LIMIT=<模擬秒> RTF=<目標即時比>
# 排程（筆電 TUF A14：快核 0–3、10–13，慢核 4–9、14–19）：Isaac ISAAC_CPUS、導航 NAV_CPUS、監督工作程序＋池 SUP_CPUS、規劃程序＋池 B_PLANNER_CPUS
set -u
WS="$(cd "$(dirname "$0")/.." && pwd)"
cd "$WS"
: "${RUN_ID:?RUN_ID 未設定}"
: "${FREEZE:?FREEZE（凍結清單）未設定}"
: "${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 未設定}"
export ROS_LOCALHOST_ONLY=1
ISAAC_PY="${ISAAC_PY:-$HOME/venvs/isaacsim-6.0.1/bin/python}"
DIR="$WS/evaluation/runs/$RUN_ID"; mkdir -p "$DIR"
MEM_MAX="${MEM_MAX:-24G}"
START="${START:-1.5,-2.8,1.5708}"; ARM="${ARM:--0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018}"
SIM_LIMIT="${SIM_LIMIT:-90}"; RTF="${RTF:-0.3}"
PLATFORM="${PLATFORM:-laptop}"
case "$PLATFORM" in                                                  # 平台排程（另登錄、凍結）：laptop＝TUF A14（快核 0–3、10–13）；desktop＝9800X3D（邏輯核 i 與 i+8 同實體核，lscpu -e 核過）
  desktop) D_ISAAC=0,8,1,9; D_NAV=2,10,7,15; D_SUP=3,11; D_PL=3,11; D_WORLD=4,12,5,13,6,14 ;;   # 11/25：規劃原 4,12 與控制伺服器重疊 ⇒ 第 136／155／159 趟控制拍外停頓 110–325 ms（計算本身 15 ms）⇒ 規劃改與監督共用 3,11
  *)       D_ISAAC=0,10,4,5,14,15; D_NAV=6,7,16,17; D_SUP=1,11; D_PL=12,13; D_WORLD=2,3,12,13,8,9 ;;
esac
ISAAC_CPUS="${ISAAC_CPUS:-$D_ISAAC}"; NAV_CPUS="${NAV_CPUS:-$D_NAV}"; SUP_CPUS="${SUP_CPUS:-$D_SUP}"; export B_PLANNER_CPUS="${B_PLANNER_CPUS:-$D_PL}"; WORLD_CPUS="${WORLD_CPUS:-$D_WORLD}"
# D2 控制鏈設定（同 c45 乾跑；保護不放寬）
export D2_PLANT=isaac D2_LENIENT=0 D2_RTF="$RTF" B_DEADLINE_MS="${B_DEADLINE_MS:-150}" AHEAD_DIAG_DEADLINE_MS="${AHEAD_DIAG_DEADLINE_MS:-150}" CAND_STREAM="${CAND_STREAM:-0}"
export B_UNIFIED=1 GMPC_FRONTEND=1 DOOR_CL_E="${DOOR_CL_E:-0.002}" DOOR_CL_EROT_DEG="${DOOR_CL_EROT_DEG:-1.5}"
export DOOR_BASE_CLEAR_M=0.10 DOOR_BASE_CLEAR_PLAN_M=0.12 GRASP_TAIL_CERT=${GRASP_TAIL_CERT:-0} TAIL_CERT=1 POOL_N="${POOL_N:-6}" CAND_STREAM_CHUNK=4 AHEAD_GC_FREEZE=1 SHARED_POOL=1 DOOR_WHEEL_FRAC="${DOOR_WHEEL_FRAC:-0.95,0.75}" DOOR_ARM_MODE=qp CSTOP_ACC_BLEND="${CSTOP_ACC_BLEND:-1}" DOOR_BASE_KEEP_M="${DOOR_BASE_KEEP_M:-0.12}"
export D2_PICK="${D2_PICK:-0}" D2_DRAWER="${D2_DRAWER:-0}" CYL_SEED="${CYL_SEED:-0}" D2_PASS="${D2_PASS:-1}" B_PASS_GOAL="${B_PASS_GOAL:-0.5,0.8,1.5708}" B_PASS_WP="${B_PASS_WP:-}" B_S_FINAL="${B_S_FINAL:-0.004}" DOOR_G_GOV=0 DOOR_QP_DUMP_DIR="$DIR/qpfail" B_SB_CAND="${B_SB_CAND:-0.43,0.45,0.47,0.49,0.51}" B_DP_CANDS="${B_DP_CANDS:-4:0.18:1.4,4:0.15:1.2,5:0.18:1.4,4:0.20:1.6}" B_APP_HO=1
export B_RTF="$RTF" B_SWEEP_S="${B_SWEEP_S:-0.035}" B_POOL_N="${B_POOL_N:-2}" B_POOL_N_PL="${B_POOL_N_PL:-2}"
say(){ echo "[$(date +%H:%M:%S)] $*" | tee -a "$DIR/run.log"; }
if ! sha256sum -c --quiet "$FREEZE" > "$DIR/freeze_check.log" 2>&1; then
  say "凍結清單核對不符（$FREEZE）⇒ 拒跑：$(head -3 "$DIR/freeze_check.log")"; exit 96
fi
cp "$FREEZE" "$DIR/versions.sha256"
set +u; source /opt/ros/jazzy/setup.bash; source install/setup.bash; set -u
PAT="[s]can_safety_shield|[w]heel_limit_guard|[v]elocity_smoother|[g]mpc_node|[g]mpc_task_node|[p]lanner_server|[w]orld_node.py|[w]orld_d2_node|[m]erge_node.py|[b]_capture_node|[b]_d2_node"
n=$(pgrep -fc "$PAT" || true)
[ -n "${LANE:-}" ] && n=0                                           # 12/26 平行車道：各車道用自己的 ROS domain，不看別的車道
if [ "$n" != "0" ]; then say "已有導航／乾跑節點在跑（$n 個）⇒ 拒跑"; exit 99; fi
say "=== D2 共同核心開門：RUN_ID=$RUN_ID START=$START SIM_LIMIT=$SIM_LIMIT RTF=$RTF domain=$ROS_DOMAIN_ID；凍結 $FREEZE 全部相符；機器 $(hostname)／$(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs)／$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1)；電源 $(powerprofilesctl get 2>/dev/null)"
say "平台 $PLATFORM 排程：Isaac $ISAAC_CPUS；導航 $NAV_CPUS；監督 $SUP_CPUS（池 $B_POOL_N）；規劃 $B_PLANNER_CPUS；控制伺服器 $WORLD_CPUS（池 $POOL_N）；展示期限 ${B_DEADLINE_MS}／${AHEAD_DIAG_DEADLINE_MS} ms（非即時）"
PIDS=()
cleanup(){
  trap - EXIT
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  for i_ in $(seq 20); do a_=0; for p in "${PIDS[@]}"; do kill -0 -- "-$p" 2>/dev/null && a_=1; done; [ $a_ = 0 ] && break; sleep 0.2; done   # 最多等 4 s，都結束就往下
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  left=$(pgrep -fc "$PAT" || true); say "收尾完成；殘留導航節點 $left"
}
trap cleanup EXIT
setsid systemd-run --user --scope -q -p MemoryMax="$MEM_MAX" -p MemorySwapMax=0 taskset -c "$ISAAC_CPUS" env -u VIRTUAL_ENV "$ISAAC_PY" -u evaluation/isaac_m8_house_d2.py --out "$DIR" --start "$START" --arm="$ARM" --sim-limit-s "$SIM_LIMIT" --rtf "$RTF" > "$DIR/sim.log" 2>&1 < /dev/null &
SIM=$!
sleep 1
P=$(pgrep -f "[i]saac_m8_house_d2.py.*runs/$RUN_ID " | head -1); [ -n "$P" ] || P=$(pgrep -f "[i]saac_m8_house_d2.py.*runs/$RUN_ID" | head -1)
say "  起 sim PID=${P:-$SIM}"
trap 'say "收到 TERM"; [ -n "${P:-}" ] && kill -TERM "$P" 2>/dev/null; sleep 3; [ -n "${P:-}" ] && kill -KILL "$P" 2>/dev/null; exit 143' TERM
trap 'say "收到 INT"; [ -n "${P:-}" ] && kill -TERM "$P" 2>/dev/null; exit 130' INT
SX=$(echo "$START" | cut -d, -f1); SY=$(echo "$START" | cut -d, -f2); SYAW=$(echo "$START" | cut -d, -f3)
PYS="env -u VIRTUAL_ENV PATH=/usr/local/bin:/usr/bin:/bin /usr/bin/python3"
if [ "${FAST_START:-0}" = "1" ]; then                                # 12/26 模擬加速：導航、控制伺服器、監督和 Isaac 同時開（等 /clock）；Isaac 一開始走、導航一就緒就定位出發。參數檔傾印與排程紀錄改在出發後背景做
  export B_READY_FILE="$DIR/nav_ready"; rm -f "$B_READY_FILE"
  if [ "${D2_DOOR_CLOSE:-0}" = "1" ]; then
    export SHIELD_SCAN_TOPIC=/scan_shield
    setsid taskset -c "$SUP_CPUS" $PYS -u evaluation/door_leaf_scan_mask.py > "$DIR/mask.log" 2>&1 < /dev/null & PIDS+=( $! )
  fi
  NO_GZ=1 BIGARENA=1 SCENE="${M8_MAP:-mission_house_m8}" NO_TRAFFIC=1 HEADING=1 GUARD=1 SHIELD=1 GMPC_TASK=1 GMPC_CMD_TOPIC=cmd_vel_nav_raw SPAWN_X="$SX" SPAWN_Y="$SY" \
    setsid taskset -c "$NAV_CPUS" ros2 launch my_omnibot_description omni_bot_dynamic.launch.py gui:=false use_arm:=true ${LAUNCH_EXTRA:-} > "$DIR/launch.log" 2>&1 < /dev/null & PIDS+=( $! )
  [ "${D2_ROS_LOG:-0}" = "1" ] && { setsid taskset -c "$NAV_CPUS" $PYS -u evaluation/far_dry/logger_node.py "$DIR/ros" > "$DIR/logger.log" 2>&1 < /dev/null & PIDS+=( $! ); }
  WENV=(env); [ -n "${WORLD_BLAS:-}" ] && WENV=(env "LD_LIBRARY_PATH=$WORLD_BLAS:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1)
  setsid taskset -c "$WORLD_CPUS" "${WENV[@]}" $PYS -u evaluation/motm_dry/world_d2_node.py "$DIR/d2" 99999 > "$DIR/world.log" 2>&1 < /dev/null & PIDS+=( $! ); WP=$!
  setsid taskset -c "$SUP_CPUS" $PYS -u evaluation/motm_b/b_d2_node.py "$DIR/sup" > "$DIR/sup.log" 2>&1 < /dev/null & PIDS+=( $! )
  why=""
  for i in $(seq 600); do                                            # 最多 120 s：Isaac 迴圈開始＋導航就緒＋控制伺服器就緒
    kill -0 "$SIM" 2>/dev/null || { why="模擬器在出發前已退出"; break; }
    kill -0 "$WP" 2>/dev/null || { why="控制伺服器提前結束"; break; }
    [ -f "$DIR/loop_on" ] && grep -q "Managed nodes are active" "$DIR/launch.log" && grep -q "world_ready" "$DIR/world.log" && { ok=1; break; }
    sleep 0.2
  done
  if [ "${ok:-0}" = "1" ]; then
    say "  Isaac 迴圈、導航、控制伺服器都就緒"
    QZ=$(/usr/bin/python3 -c "import math;print(math.sin($SYAW/2))"); QW=$(/usr/bin/python3 -c "import math;print(math.cos($SYAW/2))")
    timeout 10 ros2 topic pub -t 3 -r 4 -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: $SX, y: $SY, z: 0.0}, orientation: {z: $QZ, w: $QW}}}}" > "$DIR/initpose.log" 2>&1 || true
    sleep 1
    [ "${D2_CLEAR_COSTMAP:-0}" = "1" ] && { timeout 15 ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}" > "$DIR/clear_costmap.log" 2>&1 || say "清代價圖沒成功"; }
    touch "$B_READY_FILE"; say "  定位與代價圖完成，出發"
  else
    say "${why:-120 s 內沒就緒} ⇒ 結束模擬"; kill -TERM "${P:-$SIM}" 2>/dev/null
  fi
else
ok=0
for i in $(seq 1 150); do
  kill -0 "$SIM" 2>/dev/null || { say "模擬器在 /clock 出現前已退出"; break; }
  s1=$(timeout 3 ros2 topic echo --once --field clock.sec /clock 2>/dev/null | head -1)
  if [ -n "${s1:-}" ]; then sleep 2; s2=$(timeout 3 ros2 topic echo --once --field clock.sec /clock 2>/dev/null | head -1); [ -n "${s2:-}" ] && [ "$s2" -gt "$s1" ] 2>/dev/null && { ok=1; break; }; fi
  sleep 1
done
if [ "$ok" = "1" ]; then
  say "  /clock 前進中；啟動導航鏈"
  SX=$(echo "$START" | cut -d, -f1); SY=$(echo "$START" | cut -d, -f2); SYAW=$(echo "$START" | cut -d, -f3)
  PYS="env -u VIRTUAL_ENV PATH=/usr/local/bin:/usr/bin:/bin /usr/bin/python3"
  if [ "${D2_DOOR_CLOSE:-0}" = "1" ]; then                    # 回程關門：Shield 改吃 /scan_shield（綁定共轉期間遮門扇；Howard 11/20 選 b）
    export SHIELD_SCAN_TOPIC=/scan_shield
    setsid taskset -c "$SUP_CPUS" $PYS -u evaluation/door_leaf_scan_mask.py > "$DIR/mask.log" 2>&1 < /dev/null & PIDS+=( $! )
  fi
  NO_GZ=1 BIGARENA=1 SCENE="${M8_MAP:-mission_house_m8}" NO_TRAFFIC=1 HEADING=1 GUARD=1 SHIELD=1 GMPC_TASK=1 GMPC_CMD_TOPIC=cmd_vel_nav_raw SPAWN_X="$SX" SPAWN_Y="$SY" \
    setsid taskset -c "$NAV_CPUS" ros2 launch my_omnibot_description omni_bot_dynamic.launch.py gui:=false use_arm:=true ${LAUNCH_EXTRA:-} > "$DIR/launch.log" 2>&1 < /dev/null & PIDS+=( $! )
  setsid taskset -c "$NAV_CPUS" $PYS -u evaluation/far_dry/logger_node.py "$DIR/ros" > "$DIR/logger.log" 2>&1 < /dev/null & PIDS+=( $! )
  sleep 15
  for i in $(seq 40); do timeout 6 ros2 lifecycle get /amcl 2>/dev/null | grep -q "^active" && break; sleep 2; done
  QZ=$(python3 -c "import math;print(math.sin($SYAW/2))"); QW=$(python3 -c "import math;print(math.cos($SYAW/2))")
  timeout 10 ros2 topic pub -t 3 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: $SX, y: $SY, z: 0.0}, orientation: {z: $QZ, w: $QW}}}}" > "$DIR/initpose.log" 2>&1 || true
  sleep 3
  if [ "${D2_CLEAR_COSTMAP:-0}" = "1" ]; then                  # 12/25（第 552 趟）：AMCL 開機先當自己在地圖原點，到 /initialpose 之間約 20 s 掃到的東西都標在門口旁邊；定位後離太遠（>3 m）清不掉 ⇒ 規劃「no valid path」、車不動。定位完成後清一次
    timeout 15 ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}" > "$DIR/clear_costmap.log" 2>&1 || say "清代價圖沒成功"
  fi
  mkdir -p "$DIR/ros.side"
  for nd in planner_server map_server amcl velocity_smoother; do echo "$nd $(timeout 6 ros2 lifecycle get /$nd 2>/dev/null | head -1)" >> "$DIR/ros.side/lifecycle.txt"; done
  for nd in /gmpc_controller /scan_safety_shield /wheel_limit_guard /velocity_smoother /planner_server /amcl; do
    timeout 25 ros2 param dump "$nd" > "$DIR/ros.side/params$(echo $nd | tr '/' '_').yaml" 2> /dev/null || true
  done
  if ! grep -q "velocity_smoother active" "$DIR/ros.side/lifecycle.txt" || ! grep -q "planner_server active" "$DIR/ros.side/lifecycle.txt" || ! grep -q "amcl active" "$DIR/ros.side/lifecycle.txt"; then
    say "導航節點未就緒（$(tr '\n' ';' < "$DIR/ros.side/lifecycle.txt")）⇒ 不啟動監督節點，結束模擬"; kill -TERM "${P:-$SIM}" 2>/dev/null
  else
    # 後續研究（求解過長，12/14）：WORLD_BLAS＝OpenBLAS 函式庫資料夾 ⇒ 只有控制伺服器（含 fork 出的池／停法程序）改用 OpenBLAS、單執行緒；未設＝原本的系統 BLAS
    WENV=(env); [ -n "${WORLD_BLAS:-}" ] && WENV=(env "LD_LIBRARY_PATH=$WORLD_BLAS:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1)
    setsid taskset -c "$WORLD_CPUS" "${WENV[@]}" $PYS -u evaluation/motm_dry/world_d2_node.py "$DIR/d2" 99999 > "$DIR/world.log" 2>&1 < /dev/null & PIDS+=( $! ); WP=$!
    for i in $(seq 180); do grep -q "world_ready" "$DIR/world.log" 2>/dev/null && break; kill -0 "$WP" 2>/dev/null || break; sleep 1; done
    if ! grep -q "world_ready" "$DIR/world.log"; then say "控制伺服器未就緒 ⇒ 結束模擬"; kill -TERM "${P:-$SIM}" 2>/dev/null; fi
    setsid taskset -c "$SUP_CPUS" $PYS -u evaluation/motm_b/b_d2_node.py "$DIR/sup" > "$DIR/sup.log" 2>&1 < /dev/null & PIDS+=( $! )
    say "  控制伺服器與監督節點已啟動"
    sleep 8
    for t in /cmd_vel /cmd_vel_nav /cmd_vel_nav_raw /plan /scan /far/arm_cmd /far/handle_obs /task/conditions /task/region_status /task/gmpc_pred /d2/state /d2/out /d2/ctl; do { echo "== $t"; timeout 10 ros2 topic info -v "$t" 2>/dev/null | grep -E "Node name|Publisher count|Subscription count|Endpoint type"; } >> "$DIR/ros.side/topic_endpoints.txt"; done
    for pp in $(pgrep -f "[v]elocity_smoother|[s]can_safety_shield|[w]heel_limit_guard|[g]mpc_task_node|[p]lanner_server|[a]mcl|[b]_d2_node|[w]orld_d2_node"); do echo "$(taskset -cp $pp 2>/dev/null) $(ps -o comm= -p $pp)"; done > "$DIR/ros.side/affinity.txt" 2>/dev/null
  fi
else
  say "/clock 未前進 ⇒ 結束模擬"; kill -TERM "${P:-$SIM}" 2>/dev/null
fi
fi
wait "$SIM"; prc=$?
if [ -f "$DIR/exit_code.txt" ]; then rc=$(cat "$DIR/exit_code.txt"); else rc=72; fi
[ "$prc" != "0" ] && [ "$rc" = "0" ] && rc="$prc"
say "模擬器結束 行程碼=$prc 執行器離開碼=$rc（0 正常；70 模擬工程中止／保護鎖存；71 例外 partial；72 無離開碼）"
grep -aE "^\[fc\] |拒跑|Traceback" "$DIR/sim.log" | tail -30 | cut -c1-500 | tee -a "$DIR/run.log"
grep -a "\[d2w\]" "$DIR/world.log" 2>/dev/null | cut -c1-400 | tail -20 | tee -a "$DIR/run.log"
grep -a "\[bcap2\]" "$DIR/sup.log" 2>/dev/null | grep -vE '"what": "retr"' | cut -c1-400 | tail -25 | tee -a "$DIR/run.log"
exit "$rc"
