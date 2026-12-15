#!/usr/bin/env bash
# 後續研究 B1：替身「茶几段」評估（不開 Isaac）。起點＝穿門後客廳（門已開 85°、臂已收），終點＝茶几圓柱放進收納盒、收臂完成（pick_stowed）。
# 導航、行人、圓柱、控制器都與完整任務同一條鏈（task.env＋stub.env），只換起點與終點。
# 用法：mission/launch/run_seg.sh <TAG> [KEY=VAL ...]
#   例：mission/launch/run_seg.sh seg001 CYL_SEED=3 D2_WALKER_T0=40
# 行人時間偏移 D2_WALKER_T0（秒）：預設 58＝完整任務替身（t1async）約 68 s 到這個起點、段落起點交權約 10 s。
# 結果：evaluation/results/motm_direct/d2/<TAG>*；評分：evaluation/b_weight/seg_score.py <TAG>
source "$(dirname "$0")/_env.sh"
TAG=${1:?要給 TAG，如 seg001}; shift
QS="$(grep -E '^PASS_Q_STOW=' "$MISSION/config/task.env" | head -1 | cut -d= -f2 | awk '{print $1}')"
[ -n "$QS" ] || { echo "task.env 找不到 PASS_Q_STOW"; exit 1; }
exec bash "$MISSION/launch/run_stub.sh" "$TAG" D2_START_AT=table D2_END_AT=pick_stowed "D2_START=${SEG_START_XYT:-0.5,0.8,1.5708},$QS" D2_PHI0_DEG=85 D2_WALKER_T0=58 "$@"
