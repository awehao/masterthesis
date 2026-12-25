#!/usr/bin/env bash
# 後續研究 B（12/20）：完整任務補跑一趟（只比成功趟、失敗重跑）。用法：mission_one.sh <輸出資料夾> <TAG> <種子> <P|K12c|K12d|O|C> [等哪個程序結束的 pgrep 樣式]
M=/home/howardchen/masterthesis; D=$M/evaluation/results/motm_direct/d2
OUT=$1; TAG=$2; s=$3; k=$4; WAIT=${5:-}
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
SPD=(D2_BIN_V=0.225 D2_BIN_QD=1.2 D2_BIN_STOW_V=0.225 D2_BIN_STOW_QD=1.2)
F5=0.3934,1.6847,5.0,3.1434; F12=0.3934,1.6847,12.5,3.1434
kill_tag() { pkill -f "[n]av_watchdog.sh $1" ; pkill -f "[s]tub_end_guard.sh $1"; bash $M/mission/tools/kill_all.sh > /dev/null 2>&1; sleep 5; }
[ -n "$WAIT" ] && while pgrep -f "$WAIT" > /dev/null; do sleep 10; done
case $k in
  P) ARGS=("B_W_POLICY=drive=$F5;reach=$F5;carry=$F5" B_W_OBJ_ONLY=1 B_W_HI=25 "${SPD[@]}");;
  K12c) ARGS=("B_W_POLICY=drive=$F12;reach=$F12;carry=$F12;reach_marker=$F5;carry_marker=$F5" B_W_OBJ_ONLY=1 B_W_HI=25 "${SPD[@]}");;
  K12d) ARGS=("B_W_POLICY=reach=$F12;carry=$F12;reach_marker=$F5;carry_marker=$F5" B_W_OBJ_ONLY=1 B_W_HI=25 "${SPD[@]}");;   # 12/20 行駛段原權重（沒給 drive 組＝1,1,1,1）
  O) ARGS=();;                                     # 12/20 原主線：不帶任何倍率、原速
  C2) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08);;   # 12/25 順暢版 c2
  C3) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=dp YT_BACK=0.2 SHIELD_ALPHA=6.0 SHIELD_D0=0.0);;   # 12/25 ＋接近起步漸增＋格點會車層＋Shield 縮到停車距離
  C4) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0);;   # 12/25 下午 避障候選：先分走法＋離人 0.12 m＋掃描輪廓估行人＋縮小 Shield
  C5) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1);;   # C4＋起點→門把這段也用會車層
  C6) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25);;   # C5＋繞門扇尾端離 16 cm（用門角算）＋門角觀測筆數夠就採用
  C7) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1);;   # C6＋抓抽屜把手改關節內插、車子平順減速送進去
  C8) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1);;   # C7＋全域路徑看行人的未來位置＋手到位就閉爪／看筆（不等名目時刻）＋抓門把也走關節內插
  C9) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1);;   # 12/25 晚 C8＋全域路徑先磨平再給車子跟（不再跟著格子折線左右晃）
  C9Z) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 NAV_ZERO_OBS_VEL=1);;   # 12/25 晚 對照：C9 但不預測行人往哪走（速度當 0）
  C9D) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 W2_DIRECT=1);;   # 12/25 晚 對照：C9 但手臂模型改回「命令多快手臂就多快」
  C9F) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 WB_OBS_ROWS=0);;   # 12/25 晚 對照：C9 但手臂作用時全身求解不放避碰限制
  C10) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 OPEN_KEEP_SLK=2,4 DR_PRE_TIERS=0.08,0.12,0.16,0.20 PASS_TAIL_RETRY=40);;   # 12/25 晚 C9＋三個防失敗的修正：開門前幾步的離門下界放鬆 2 mm（只差零點幾毫米就判無解）＋筆滑到抽屜裡面時再退遠一點伸進去＋偶發「太近」先煞再重算
  C11) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 OPEN_KEEP_SLK=2,4 DR_PRE_TIERS=0.08,0.12,0.16,0.20 PASS_TAIL_RETRY=40 PATH_WIDE=1);;   # 12/25 晚 C10＋路線往空的地方靠（離牆、家具太近會限速 ⇒ 在原路線左右 40 cm 內找走起來最快的線）
  C11Z) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 OPEN_KEEP_SLK=2,4 DR_PRE_TIERS=0.08,0.12,0.16,0.20 PASS_TAIL_RETRY=40 PATH_WIDE=1 NAV_ZERO_OBS_VEL=1);;   # 對照：C11 但不預測行人往哪走（速度當 0）
  C11D) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 OPEN_KEEP_SLK=2,4 DR_PRE_TIERS=0.08,0.12,0.16,0.20 PASS_TAIL_RETRY=40 PATH_WIDE=1 W2_DIRECT=1);;   # 對照：C11 但手臂模型改回「命令多快手臂就多快」
  C11F) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0 D2_APP_YIELD=1 D2_LEAF_KEEP=0.16 DC_LEAF_N2=25 DR_JBLEND=1 PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PICK_EARLY=1 D2_APP_JB=1 HALT_OBS=1 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 OPEN_KEEP_SLK=2,4 DR_PRE_TIERS=0.08,0.12,0.16,0.20 PASS_TAIL_RETRY=40 PATH_WIDE=1 WB_OBS_ROWS=0);;   # 對照：C11 但手臂作用時全身求解不放避碰限制
  CN) ARGS=(PRESET=candidate_b_weight DR_AIM_KEEP=1 DR_CLOSE_VIS_MAX=0.06 D2_YREF_WN=4 D2_YREF_DB=0.08 PICK_SOFT_T=1.0 D2_YIELD_SIDE=0 SHIELD_ALPHA=6.0 SHIELD_D0=0.0);;   # 12/25 下午 不做會車（只靠 CBF＋縮小 Shield）
  C) ARGS=(PRESET=candidate_b_weight);;            # 12/20 候選基準（同 K12c，走 PRESET）
  *) echo "未知組 $k"; exit 1;;
esac
[ -n "${EXTRA:-}" ] && ARGS+=($EXTRA)                  # 12/25 附加開關（空白分隔 KEY=VAL；mission_set.sh 也會帶到）
for i in $(seq 1 60); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 10; done
pgrep -f "[r]un_d2_stub.sh" > /dev/null && { echo "$(date +%H:%M) 前一趟沒收乾淨，收掉"; kill_tag ""; }
for i in $(seq 1 60); do t=$(cat /sys/class/hwmon/hwmon2/temp1_input); [ $t -le 75000 ] && break; sleep 10; done
echo "$(date +%H:%M:%S) $TAG CYL_SEED=$s ${ARGS[*]} (CPU $((t/1000))°C)"
bash $M/mission/launch/run_stub.sh $TAG CYL_SEED=$s "${ARGS[@]}" > /dev/null 2>&1
got=""
for i in $(seq 1 540); do
  [ -f $D/${TAG}_stub.json ] && { got=$TAG; break; }; [ -f $D/${TAG}r_stub.json ] && { got=${TAG}r; break; }; sleep 5
done
if [ -z "$got" ]; then echo "$(date +%H:%M) $TAG 45 分鐘沒結果，收掉"; kill_tag $TAG; echo "{\"tag\": \"$TAG\", \"ok\": false, \"why\": [\"wall_timeout\"]}" >> $OUT/runs.jsonl; exit 0; fi
sleep 15
for i in $(seq 1 40); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 3; done
pgrep -f "[r]un_d2_stub.sh" > /dev/null && kill_tag $TAG
nice -n 10 $PY $M/evaluation/b_weight/mission_score.py $got --append $OUT/runs.jsonl
echo "mission_one $TAG done $(date '+%m-%d %H:%M:%S')"
