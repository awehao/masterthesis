#!/usr/bin/env bash
# 後續研究 B（12/20）：mission_check2 發現 ka 12.5／20 在抽屜內取筆 APPROACH 收不進（approach_not_reached，ep 23／78 mm；ka 5 正常）
# ⇒ 依物品分組（weights.py reach_marker／carry_marker）：K12c＝圓柱 ka 12.5、筆 ka 5（F），其餘同 mission_check2（放盒收臂 ×1.5、OBJ_ONLY、B_W_HI）。
# 先補評分還沒記的 bm2_P_s2（停 mission_check2 時正在跑），再跑 K12c 種子 1、2、P 種子 3、K12c 種子 3。輸出同 mission_check2_1/runs.jsonl。
M=/home/howardchen/masterthesis; D=$M/evaluation/results/motm_direct/d2
OUT=${1:?輸出資料夾}; mkdir -p "$OUT"
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
SPD=(D2_BIN_V=0.225 D2_BIN_QD=1.2 D2_BIN_STOW_V=0.225 D2_BIN_STOW_QD=1.2)
F5=0.3934,1.6847,5.0,3.1434; F12=0.3934,1.6847,12.5,3.1434
kill_tag() { pkill -f "[n]av_watchdog.sh $1" ; pkill -f "[s]tub_end_guard.sh $1"; bash $M/mission/tools/kill_all.sh > /dev/null 2>&1; sleep 5; }
recorded() { grep -q "\"tag\": \"$1\"" $OUT/runs.jsonl 2>/dev/null || grep -q "\"tag\": \"${1}r\"" $OUT/runs.jsonl 2>/dev/null; }
score_if_done() {   # 已有結果但沒記 ⇒ 補評分
  local T=$1 got=""
  [ -f $D/${T}_stub.json ] && got=$T; [ -z "$got" ] && [ -f $D/${T}r_stub.json ] && got=${T}r
  [ -n "$got" ] && ! recorded $T && nice -n 10 $PY $M/evaluation/b_weight/mission_score.py $got --append $OUT/runs.jsonl
}
for i in $(seq 1 360); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 5; done   # 等 bm2_P_s2 跑完（最多 30 分）
sleep 20; score_if_done bm2_P_s2
for job in "K12c 1" "K12c 2" "P 3" "K12c 3"; do
  set -- $job; k=$1; s=$2
  case $k in
    P) TAG=bm2_P_s$s; ARGS=("B_W_POLICY=drive=$F5;reach=$F5;carry=$F5");;
    K12c) TAG=bm3_K12c_s$s; ARGS=("B_W_POLICY=drive=$F12;reach=$F12;carry=$F12;reach_marker=$F5;carry_marker=$F5");;
  esac
  ARGS+=(B_W_OBJ_ONLY=1 B_W_HI=25 "${SPD[@]}")
  if [ -f $D/${TAG}_stub.json ] || [ -f $D/${TAG}r_stub.json ]; then echo "$TAG 已有結果"; score_if_done $TAG; continue; fi
  for i in $(seq 1 60); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 10; done
  pgrep -f "[r]un_d2_stub.sh" > /dev/null && { echo "$(date +%H:%M) 前一趟沒收乾淨，收掉"; kill_tag ""; }
  for i in $(seq 1 60); do t=$(cat /sys/class/hwmon/hwmon2/temp1_input); [ $t -le 75000 ] && break; sleep 10; done
  echo "$(date +%H:%M:%S) $TAG CYL_SEED=$s ${ARGS[*]} (CPU $((t/1000))°C)"
  bash $M/mission/launch/run_stub.sh $TAG CYL_SEED=$s "${ARGS[@]}" > /dev/null 2>&1
  got=""
  for i in $(seq 1 540); do
    [ -f $D/${TAG}_stub.json ] && { got=$TAG; break; }; [ -f $D/${TAG}r_stub.json ] && { got=${TAG}r; break; }; sleep 5
  done
  if [ -z "$got" ]; then echo "$(date +%H:%M) $TAG 45 分鐘沒結果，收掉"; kill_tag $TAG; echo "{\"tag\": \"$TAG\", \"ok\": false, \"why\": [\"wall_timeout\"]}" >> $OUT/runs.jsonl; continue; fi
  sleep 15
  for i in $(seq 1 40); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 3; done
  pgrep -f "[r]un_d2_stub.sh" > /dev/null && kill_tag $TAG
  nice -n 10 $PY $M/evaluation/b_weight/mission_score.py $got --append $OUT/runs.jsonl
done
echo "mission_check3 done $(date '+%m-%d %H:%M:%S')"
