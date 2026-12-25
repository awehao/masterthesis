#!/usr/bin/env bash
# Headless batch of DYNAMIC-obstacle trials on the ported omni_bot, GMPC + CBF.
# Obstacles are detected from /scan (obstacle_source:=scan, the Sprint-B real
# perception) or read from ground truth (obstacle_source:=truth, baseline).
# Runs in the background (gz sim -s); results land on disk.
#
# Per trial: launch omni_bot_dynamic (headless) -> reset AMCL -> record.sh
# (captures /gmpc/obstacles + /gmpc/solve_time_ms + /gmpc/min_h) -> publish goal
# -> goal_watcher races recorder -> clean finalize -> analyze.py.
#
# Usage:
#   ./run_omnibot_dynamic.sh [N_TRIALS] [DURATION_S] [GOAL_X] [GOAL_Y] [METHOD]
#     METHOD = gmpc_scan (default) | gmpc_scan_nosm | gmpc_nocbf | gmpc_truth | mppi | rpp
#       gmpc_scan      = our GMPC+CBF, obstacles from /scan (real perception)
#       gmpc_scan_nosm = gmpc_scan but velocity_smoother OFF (smoother ablation)
#       gmpc_truth     = our GMPC+CBF, obstacles from ground truth (ablation)
#       mppi           = Nav2 controller_server + MPPIController baseline
#       rpp            = Nav2 controller_server + RegulatedPurePursuit baseline
# Examples:
#   ./run_omnibot_dynamic.sh 15 200 17 17 gmpc_scan
#   ./run_omnibot_dynamic.sh 15 200 17 17 mppi
#
# Output (METHOD kept separate so runs don't overwrite):
#   bags/<analyze_method>__<tag>_seed<i>/   logs/<analyze_method>__<tag>_seed<i>.log
#   results/omnibot_dynamic_<METHOD>.csv

WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "${WS_ROOT}/install/setup.bash"

set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 11/27 PAR_SAFE=1＋PAR_ID=<n>：平行車道模式（N1 同時跑多個模擬；每車道自己的 ROS_DOMAIN_ID／GZ_PARTITION、鎖檔、只收自己 session 的程序）。未設＝原行為。
LOCKFILE="/tmp/omnibot_dynamic${PAR_ID:+_${PAR_ID}}.pid"
if [ -f "$LOCKFILE" ] && kill -0 "$(cat "$LOCKFILE" 2>/dev/null)" 2>/dev/null; then
    echo "ERROR: another run_omnibot_dynamic.sh is already running (pid $(cat "$LOCKFILE"))."
    echo "       Stop it first:  pkill -TERM -f run_omnibot_dynamic.sh"
    exit 1
fi
echo $$ > "$LOCKFILE"

N_TRIALS="${1:-5}"
DURATION="${2:-200}"
GOAL_X="${3:-17.0}"
GOAL_Y="${4:-17.0}"
METHOD="${5:-gmpc_scan}"     # gmpc_scan | gmpc_truth | mppi | rpp

# GUI=1 runs the very same sequence with the gz window open, so a run can be
# WATCHED under exactly the benchmark conditions (same waits, same AMCL reset,
# same goal handshake). Default stays headless: that is how the N=40 numbers
# were recorded, and rendering steals time from the gpu_lidar.
GUI="${GUI:-0}"
if [ "$GUI" = "1" ]; then GUI_ARG="gui:=true"; else GUI_ARG="gui:=false"; fi

# ARM=1 mounts the Lite 6 for the run (Phase 2 check: does carrying the arm
# change navigation?). Default 0 = the exact robot the N=40 numbers came from.
ARM="${ARM:-0}"
if [ "$ARM" = "1" ]; then GUI_ARG="$GUI_ARG use_arm:=true"; fi

case "$METHOD" in
  gmpc_scan_heading)
                  # Same stack as gmpc_scan; HEADING=1 enables the optional
                  # heading objective in the launch. gmpc_scan itself is
                  # untouched, and results go to their own tag.
                  export HEADING=1
                  LAUNCH_ARGS="omni_bot_dynamic.launch.py $GUI_ARG obstacle_source:=scan"
                  AMETHOD="gmpc_cbf"; TAG="scan_heading" ;;
  gmpc_scan)      LAUNCH_ARGS="omni_bot_dynamic.launch.py $GUI_ARG obstacle_source:=scan";                    AMETHOD="gmpc_cbf"; TAG="scan"      ;;
  gmpc_scan_nosm) LAUNCH_ARGS="omni_bot_dynamic.launch.py $GUI_ARG obstacle_source:=scan use_smoother:=false"; AMETHOD="gmpc_cbf"; TAG="scan_nosm" ;;
  gmpc_truth)     LAUNCH_ARGS="omni_bot_dynamic.launch.py $GUI_ARG obstacle_source:=truth";                   AMETHOD="gmpc_cbf"; TAG="truth"     ;;
  gmpc_nocbf)     LAUNCH_ARGS="omni_bot_dynamic.launch.py $GUI_ARG obstacle_source:=scan cbf:=false";    AMETHOD="gmpc_cbf"; TAG="nocbf"     ;;
  mppi)           LAUNCH_ARGS="omni_bot_baseline.launch.py $GUI_ARG method:=mppi";                            AMETHOD="mppi";     TAG="mppi"      ;;
  rpp)            LAUNCH_ARGS="omni_bot_baseline.launch.py $GUI_ARG method:=rpp";                             AMETHOD="rpp";      TAG="rpp"       ;;
  dwb)            LAUNCH_ARGS="omni_bot_baseline.launch.py $GUI_ARG method:=dwb";                             AMETHOD="dwb";      TAG="dwb"       ;;
  *) echo "ERROR: METHOD (arg 5) = gmpc_scan | gmpc_scan_nosm | gmpc_nocbf | gmpc_truth | mppi | rpp | dwb"; exit 1 ;;
esac

LAUNCH_ARGS="$LAUNCH_ARGS${LAUNCH_EXTRA:+ $LAUNCH_EXTRA}"   # 12/25：額外的 launch 參數（例 robot_radius:=0.40）；預設空＝不變
TAG="${TAG}${TAG_SUFFIX:-}"            # 11/26：先導／新批次加後綴，避免覆蓋同名 log 與 bag
OUT_CSV="${OUT_CSV:-${HERE}/results/omnibot_dynamic_${METHOD}.csv}"   # 11/26：可改輸出（下一行會 rm 舊檔，既有結果不能被先導覆蓋）
mkdir -p "${HERE}/bags" "${HERE}/logs" "${HERE}/results"
rm -f "$OUT_CSV"

NODE_PAT='gz sim|ros2 launch|ros2 bag|ros2 topic pub|ros_gz_sim'
NODE_PAT+='|nav2_map_server|nav2_amcl|nav2_planner|nav2_lifecycle_manager'
NODE_PAT+='|map_server|amcl|planner_server|lifecycle_manager'
NODE_PAT+='|goal_to_plan_relay|gmpc_node|scan_relay|odom_tf_broadcaster'
NODE_PAT+='|scan_obstacle_tracker|obstacle_aggregator|dynamic_obstacle_driver'
NODE_PAT+='|parameter_bridge|robot_state_publisher|foxglove_bridge'
NODE_PAT+='|ekf_node|ekf_global|robot_localization'
NODE_PAT+='|controller_server|smoother_server|behavior_server'
NODE_PAT+='|bt_navigator|waypoint_follower|velocity_smoother'

PIDS=()
MANIFEST_ID=""
cleanup() {
    echo "[$(date +%T)] [trial] cleanup ..."
    for pid in "${PIDS[@]}"; do
        pkill -INT -P "$pid" 2>/dev/null || true
        kill  -INT     "$pid" 2>/dev/null || true
    done
    sleep 3
    if [ "${PAR_SAFE:-0}" = "1" ]; then
        # 平行車道：只收同一 session（車道的 setsid）裡、本腳本與其上層以外的程序；不用名稱比對、不重啟全域 ros2 daemon
        local sid_ p_
        sid_=$(ps -o sid= -p $$ | tr -d ' ')
        for sig_ in INT KILL; do
            p_=$(pgrep -s "$sid_" | grep -vxE "$$|$PPID|$sid_|$BASHPID" | tr '\n' ' ')
            [ -n "$p_" ] && kill -$sig_ $p_ 2>/dev/null || true
            sleep 2
        done
        PIDS=()
        return 0
    fi
    pkill -INT -f "$NODE_PAT" 2>/dev/null || true
    sleep 2
    pkill -KILL -f "$NODE_PAT" 2>/dev/null || true
    sleep 1
    ros2 daemon stop  > /dev/null 2>&1 || true
    sleep 1
    ros2 daemon start > /dev/null 2>&1 || true
    sleep 2
    PIDS=()
}
# Ctrl-C must not leave a manifest stuck at "starting": a half-written trial
# has to be visibly aborted, not silently indistinguishable from a good one.
trap 'echo "[$(date +%T)] interrupted -> stopping batch";
      [ -n "${MANIFEST_ID:-}" ] && "${HERE}/archive_experiment_manifest.sh" finalize "$MANIFEST_ID" aborted 130 || true;
      cleanup; exit 130' INT TERM
trap 'cleanup; rm -f "$LOCKFILE"' EXIT

# POSES_CSV=<file> draws this trial's start AND goal from that file's row for
# the seed, so a long batch covers many different traverses instead of
# repeating one. Without it the fixed GOAL_X/GOAL_Y and a (0,0) spawn are used,
# which is what every earlier result did.
pose_for_seed() {
    local seed="$1"
    [ -z "${POSES_CSV:-}" ] && return 1
    [ -f "$POSES_CSV" ]     || { echo "    POSES_CSV not found: $POSES_CSV"; return 1; }
    local row
    row="$(awk -F, -v s="$seed" 'NR>1 && $1==s {print; exit}' "$POSES_CSV")"
    [ -n "$row" ] || return 1
    SPAWN_X="$(echo "$row" | cut -d, -f2)"; SPAWN_Y="$(echo "$row" | cut -d, -f3)"
    GOAL_X="$(echo  "$row" | cut -d, -f4)"; GOAL_Y="$(echo  "$row" | cut -d, -f5)"
    export SPAWN_X SPAWN_Y
    return 0
}

run_trial() {
    local seed="$1"
    pose_for_seed "$seed" || true
    local run_tag="${TAG}_seed${seed}"
    local log_file="${HERE}/logs/${AMETHOD}__${run_tag}.log"
    local bag_dir="${HERE}/bags/${AMETHOD}__${run_tag}"
    # Move aside rather than delete: an anomaly worth analysing was lost once
    # because the next batch reused this directory. Old copies accumulate under
    # __prev_<time> and can be cleared by hand when no longer wanted.
    [ -d "$bag_dir" ] && mv "$bag_dir" "${bag_dir}__prev_$(date +%H%M%S)" 2>/dev/null
    true
    rm -f  "$log_file"

    # Provenance BEFORE anything runs: code state, the actual input files and
    # their hashes. A bag without one of these cannot be attributed later, and
    # that is exactly how a figure ended up labelled with settings nobody could
    # confirm. ALLOW_UNARCHIVED=1 downgrades this to a warning for scratch runs;
    # a real batch must fail closed rather than mint anonymous data.
    if ! METHOD="$METHOD" SEED="$seed" "${HERE}/archive_experiment_manifest.sh" \
            prepare "${AMETHOD}__${run_tag}" "$METHOD" "$seed" "$bag_dir"; then
        if [ "${ALLOW_UNARCHIVED:-0}" = "1" ]; then
            echo "[$(date +%T)]     WARNING: manifest failed, continuing (ALLOW_UNARCHIVED=1)"
        else
            echo "[$(date +%T)]     manifest failed -- refusing to run un-archived trial ${seed}"
            return 1
        fi
    fi
    MANIFEST_ID="${AMETHOD}__${run_tag}"

    echo "=========================================================="
    echo "[$(date +%T)] TRIAL ${seed}/${N_TRIALS}  method=${METHOD}  start=(${SPAWN_X:-0.0},${SPAWN_Y:-0.0})  goal=(${GOAL_X},${GOAL_Y})  dur=${DURATION}s"
    echo "=========================================================="

    # 1. headless dynamic world + omni_bot + (GMPC-CBF | MPPI | RPP) + perception
    echo "[$(date +%T)] [1/5] launch ($([ "$GUI" = "1" ] && echo "GUI" || echo "headless")\
$([ "$ARM" = "1" ] && echo ", arm")$([ "${DETOUR:-0}" = "1" ] && echo ", detour"), method=${METHOD}) ..."
    # Record the configuration INTO the log. Without this a bag cannot be
    # attributed to a configuration after the fact, which already led to a
    # figure being labelled with settings that were never verified.
    {
      echo "### CONFIG $(date +%T)"
      echo "###   launch: $LAUNCH_ARGS"
      echo "###   traverse: (${SPAWN_X:-0.0},${SPAWN_Y:-0.0}) -> (${GOAL_X},${GOAL_Y})"
      for v in BIGARENA ARENA TRAJ GUI ARM DETOUR DETOUR_OFFSET DETOUR_VX_FLOOR DETOUR_CLEAR_REF \
               DETOUR_CLEAR_PAD DETOUR_SIDE_PROJ PLAN_BLEND \
               HORIZON SPAWN_X SPAWN_Y POSES_CSV GOAL_DELAY_MIN GOAL_DELAY_MAX INFLATION CBF_VEL_MARGIN CBF_PRUNE_RANGE CBF_FAR_STRIDE ST_WEIGHT PROG_WEIGHT CBF_ALPHA CBF_SAFE_MARGIN PLANNER_SCAN CBF_SLACK_W STUCK_WINDOW STUCK_PROGRESS STATIC_MARGIN \
               CBF_MARGIN_GROWTH AX_MAX AY_MAX AZ_MAX \
               STATIC_WINDOW MIN_NET_SPEED STATIC_KEEP_VEL MIN_CLUSTER_PTS EKF_REJECT REPLAN BASE_ACCEL \
               AMMR_OBSTACLE_MODE AMMR_TRAJ_FILE TAG_SUFFIX OUT_CSV; do
        echo "###   $v=${!v-<unset>}"
      done
    } >> "$log_file"
    ros2 launch my_omnibot_description $LAUNCH_ARGS \
        >> "$log_file" 2>&1 < /dev/null &
    PIDS+=( $! )
    # Wait on real readiness signals rather than a flat sleep sized for the
    # worst case; see trial_start.py. Costs ~87 s of the old shell version.
    echo "[$(date +%T)] [2/5] wait for stack + reset AMCL ..."
    # PIPESTATUS, not the pipeline's status: that would be tee's, which always
    # succeeds, so a failed bring-up would sail through and record a dead trial.
    python3 "${HERE}/trial_start.py" --phase prepare \
        --goal-x "$GOAL_X" --goal-y "$GOAL_Y" \
        --start-x "${SPAWN_X:-0.0}" --start-y "${SPAWN_Y:-0.0}" 2>&1 | tee -a "$log_file"
    if [ "${PIPESTATUS[0]}" -ne 0 ]; then
        echo "[$(date +%T)]     bring-up failed -- skipping trial ${seed}"
        "${HERE}/archive_experiment_manifest.sh" finalize "$MANIFEST_ID" failed 1 || true
        cleanup
        return 1
    fi

    # 3. record (record.sh already captures /gmpc/obstacles + diagnostics)
    # 底盤真值位姿：這支 runner 跑的是 omni_bot，但 record.sh 的清單原本寫死
    # /model/ammr_base/pose，而且這條 launch 只橋接了障礙物的位姿——所以這些
    # 趟根本沒有任何底盤真值可比對，/odom 是唯一的位置來源。場景廣播器已經在
    # 發布每個移動模型的真實位姿，中繼一條出來即可，世界與模型都不必改。
    GZ_WORLD="${GZ_WORLD:-$([ "${BIGARENA:-0}" = "1" ] && echo bigarena \
                           || { [ "${ARENA:-0}" = "1" ] && echo arena \
                                || echo random_room; })}"
    python3 "${HERE}/gz_truth_relay.py" --model omni_bot \
        --in-topic "/world/${GZ_WORLD}/dynamic_pose/info" \
        >> "$log_file" 2>&1 < /dev/null &
    PIDS+=( $! )
    echo "[$(date +%T)] [3/5] 底盤真值中繼 -> /model/omni_bot/pose（world=${GZ_WORLD}）"
    ROBOT_POSE_TOPIC=/model/omni_bot/pose \
    "${HERE}/record.sh" "$AMETHOD" "$run_tag" "$DURATION" \
        >> "$log_file" 2>&1 < /dev/null &
    REC_PID=$!
    PIDS+=( $REC_PID )

    # 3b. scheduled 情境（11/26 動態能力比較）：相位 0 定位 → 確認 → 單次 /case_start → 移動確認。
    # 同一份 AMMR_TRAJ_FILE＋同一種子 ⇒ 每個方法遇到同一組動態障礙時序（legacy 相位由啟動時序決定、不可重現）。
    # 流程與 run_bigarena_isaac.sh 相同；gz 端多一步瞬移（障礙物是 kinematic，驅動在 /case_start 前只送零速度）。
    if [ "${AMMR_OBSTACLE_MODE:-legacy}" = "scheduled" ]; then
        local cs_pre="${HERE}/logs/${AMETHOD}__${run_tag}"
        local cs_fail=""
        if [ -z "${AMMR_TRAJ_FILE:-}" ]; then
            cs_fail="AMMR_TRAJ_FILE 未設"
        elif ! python3 "${HERE}/preposition_obstacles_gz.py" --traj "$AMMR_TRAJ_FILE" --world "$GZ_WORLD" \
                --out "${cs_pre}_prepos.json" >> "$log_file" 2>&1; then
            cs_fail="相位 0 瞬移失敗"
        else
            sleep 1
            if ! timeout 40 python3 "${HERE}/case_start_check.py" preposition --traj "$AMMR_TRAJ_FILE" \
                    --out "${cs_pre}_preposition.json" >> "$log_file" 2>&1; then
                cs_fail="相位 0 定位未通過"
            elif ! timeout 90 python3 "${HERE}/publish_case_start.py" --out "${cs_pre}_case_start.json" >> "$log_file" 2>&1; then
                cs_fail="/case_start 握手未完成"
            elif ! timeout 40 python3 "${HERE}/case_start_check.py" moving --traj "$AMMR_TRAJ_FILE" \
                    --out "${cs_pre}_moving.json" >> "$log_file" 2>&1; then
                cs_fail="移動體未如預期啟動"
            fi
        fi
        if [ -n "$cs_fail" ]; then
            echo "[$(date +%T)]     scheduled: ${cs_fail} -- skipping trial ${seed}"
            "${HERE}/archive_experiment_manifest.sh" finalize "$MANIFEST_ID" failed 1 || true
            cleanup
            return 1
        fi
        echo "[$(date +%T)] [3b] scheduled 情境就緒：phase_epoch=$(python3 -c "import json;print(json.load(open('${cs_pre}_case_start.json')).get('phase_epoch'))" 2>/dev/null)"
    fi

    # 4. publish the goal, retrying until /plan comes back
    echo "[$(date +%T)] [4/5] publish goal, wait for /plan ..."
    # --seed makes the release-to-goal delay reproducible per trial: the
    # obstacles wait on their start points, so this delay is the only thing
    # setting their phase when the robot sets off.
    python3 "${HERE}/trial_start.py" --phase goal \
        --goal-x "$GOAL_X" --goal-y "$GOAL_Y" --seed "$seed" \
        --goal-delay-min "${GOAL_DELAY_MIN:-1.0}" \
        --goal-delay-max "${GOAL_DELAY_MAX:-5.0}" 2>&1 | tee -a "$log_file"
    if [ "${PIPESTATUS[0]}" -ne 0 ]; then
        echo "[$(date +%T)]     no plan -- skipping trial ${seed}"
        "${HERE}/archive_experiment_manifest.sh" finalize "$MANIFEST_ID" failed 1 || true
        cleanup
        return 1
    fi

    # 5. goal_watcher races the recorder
    echo "[$(date +%T)] [5/5] waiting for goal (tol=0.30 m, cap ${DURATION}s) ..."
    python3 "${HERE}/goal_watcher.py" \
        --goal-x "$GOAL_X" --goal-y "$GOAL_Y" --tol 0.30 --timeout "$DURATION" \
        >> "$log_file" 2>&1 < /dev/null &
    WATCH_PID=$!
    PIDS+=( $WATCH_PID )
    wait -n "$REC_PID" "$WATCH_PID" 2>/dev/null || true

    if kill -0 "$WATCH_PID" 2>/dev/null; then
        echo "[$(date +%T)]     ${DURATION}s cap hit without reaching goal"
        pkill -INT -P "$WATCH_PID" 2>/dev/null || true
        kill  -INT    "$WATCH_PID" 2>/dev/null || true
    else
        echo "[$(date +%T)]     goal reached -> flushing recorder"
        sleep 2
        pkill -INT -P "$REC_PID" 2>/dev/null || true
        kill  -INT    "$REC_PID" 2>/dev/null || true
    fi
    for _ in $(seq 1 15); do kill -0 "$REC_PID" 2>/dev/null || break; sleep 1; done

    # Parameters as the NODES received them, not as the YAML meant them -- the
    # only record that can settle "was the shield actually on, and with which
    # alpha" after the fact.
    #
    # Captured HERE, after the run and before cleanup kills the nodes, and not
    # between bring-up and the goal. The dynamic obstacles start moving the
    # moment their driver node starts (dynamic_obstacle_driver creates its timer
    # in __init__, with no release gate), so everything between launch and the
    # goal handshake sets their phase when the robot sets off. Putting a ~10 s
    # parameter dump there silently changed which obstacles the robot met: the
    # same route ran 22.0 m one way and 30.0 m the other. The nodes are still
    # alive at this point, so the evidence is identical and the trial is not
    # perturbed.
    "${HERE}/archive_experiment_manifest.sh" params "$MANIFEST_ID" || true

    cleanup

    "${HERE}/archive_experiment_manifest.sh" finalize "$MANIFEST_ID" completed 0 || true

    echo "[$(date +%T)] analyze ${run_tag} ..."
    python3 "${HERE}/analyze.py" "$bag_dir" --method "$AMETHOD" --run "$run_tag" --out "$OUT_CSV" \
        || echo "    analyze.py failed for ${run_tag}"
}

echo "[$(date +%T)] === omni_bot DYNAMIC batch: method=${METHOD} N=${N_TRIALS}, dur=${DURATION}s, goal=(${GOAL_X},${GOAL_Y}) ==="
for s in $(seq "${SEED_FIRST:-1}" $(( ${SEED_FIRST:-1} + N_TRIALS - 1 ))); do   # SEED_FIRST：從指定路線列開始（11/26）
    run_trial "$s" || echo "[$(date +%T)] trial ${s} skipped"
done

echo
echo "[$(date +%T)] === DONE. results: ${OUT_CSV} ==="
column -s, -t "$OUT_CSV" 2>/dev/null | cut -c1-170 || cat "$OUT_CSV"
echo "next: paste ${OUT_CSV} here"
