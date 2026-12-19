#!/usr/bin/env bash
# 後續研究 B（12/19）：新 ka 完整住宅任務驗證。三組都是放盒＋收臂 ×1.5（D2_BIN_*，圓柱與筆同一取物控制器）＋分任務查表
# （B_W_POLICY drive／reach／carry＋B_W_OBJ_ONLY=1：只在夾圓柱／筆時套；開門、抽屜把手、回程門把維持原權重），差別只在 ka：
#   P＝F（ka 5）、K12＝ka 12.5、K20＝ka 20（B_W_HI=25 放寬包裝上限）。倍率語意同 12/16 mission_check（舊語意）。
# 用法：mission_check2.sh <輸出資料夾> [種子 ...]（預設 1 2 3）；每種子 P、K12、K20 各一趟，交替跑；已有結果的略過。
M=/home/howardchen/masterthesis; D=$M/evaluation/results/motm_direct/d2
OUT=${1:?輸出資料夾}; shift; SEEDS=${*:-1 2 3}
mkdir -p "$OUT"
SPD=(D2_BIN_V=0.225 D2_BIN_QD=1.2 D2_BIN_STOW_V=0.225 D2_BIN_STOW_QD=1.2)
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
kill_tag() { pkill -f "[n]av_watchdog.sh $1" ; pkill -f "[s]tub_end_guard.sh $1"; bash $M/mission/tools/kill_all.sh > /dev/null 2>&1; sleep 5; }
for s in $SEEDS; do
  for k in ${KS:-P K12 K20}; do
    case $k in P) KA=5.0;; K12) KA=12.5;; K20) KA=20.0;; esac
    W=0.3934,1.6847,$KA,3.1434
    TAG=bm2_${k}_s$s${SUF:-}
    if [ -f $D/${TAG}_stub.json ] || [ -f $D/${TAG}r_stub.json ]; then echo "$TAG 已有結果，略過"; continue; fi
    for i in $(seq 1 60); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 10; done
    pgrep -f "[r]un_d2_stub.sh" > /dev/null && { echo "$(date +%H:%M) 前一趟沒收乾淨，收掉"; kill_tag ""; }
    for i in $(seq 1 60); do t=$(cat /sys/class/hwmon/hwmon2/temp1_input); [ $t -le 75000 ] && break; sleep 10; done
    ARGS=("B_W_POLICY=drive=$W;reach=$W;carry=$W" B_W_OBJ_ONLY=1 B_W_HI=25 "${SPD[@]}")
    echo "$(date +%H:%M:%S) $TAG CYL_SEED=$s ${ARGS[*]} (CPU $((t/1000))°C)"
    bash $M/mission/launch/run_stub.sh $TAG CYL_SEED=$s "${ARGS[@]}" > /dev/null 2>&1
    got=""
    for i in $(seq 1 540); do   # 牆鐘上限 45 分鐘（一趟約 20 分鐘）
      [ -f $D/${TAG}_stub.json ] && { got=$TAG; break; }; [ -f $D/${TAG}r_stub.json ] && { got=${TAG}r; break; }; sleep 5
    done
    if [ -z "$got" ]; then echo "$(date +%H:%M) $TAG 45 分鐘沒結果，收掉"; kill_tag $TAG; echo "{\"tag\": \"$TAG\", \"ok\": false, \"why\": [\"wall_timeout\"]}" >> $OUT/runs.jsonl; continue; fi
    sleep 15
    for i in $(seq 1 40); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 3; done
    pgrep -f "[r]un_d2_stub.sh" > /dev/null && kill_tag $TAG
    nice -n 10 $PY $M/evaluation/b_weight/mission_score.py $got --append $OUT/runs.jsonl
  done
done
echo "mission_check2 done $(date '+%m-%d %H:%M:%S')"
