#!/usr/bin/env bash
# 後續研究 B（12/16）：完整住宅任務替身，比「整趟原權重 O」vs「分任務查表 L」（茶几圓柱／抽屜筆的取物段＋行駛段用最佳固定 F，
# 開門、抽屜把手、回程門把維持原權重；B_W_POLICY＋B_W_OBJ_ONLY=1，倍率語意同搜尋＝舊語意）。
# 用法：mission_check.sh <輸出資料夾> [種子 ...]（預設 1 2 3）；每種子 L、O 各一趟，交替跑；已有結果的略過。
# 補跑失敗格（只比成功趟）：KS=O SUF=b mission_check.sh <輸出資料夾> 3 ⇒ bm_O_s3b
M=/home/howardchen/masterthesis; D=$M/evaluation/results/motm_direct/d2
OUT=${1:?輸出資料夾}; shift; SEEDS=${*:-1 2 3}
mkdir -p "$OUT"
F=0.3934,1.6847,5.0,3.1434
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
kill_tag() { pkill -f "[n]av_watchdog.sh $1" ; pkill -f "[s]tub_end_guard.sh $1"; bash $M/mission/tools/kill_all.sh > /dev/null 2>&1; sleep 5; }
for s in $SEEDS; do
  for k in ${KS:-L O}; do
    TAG=bm_${k}_s$s${SUF:-}
    if [ -f $D/${TAG}_stub.json ] || [ -f $D/${TAG}r_stub.json ]; then echo "$TAG 已有結果，略過"; continue; fi
    for i in $(seq 1 60); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 10; done
    pgrep -f "[r]un_d2_stub.sh" > /dev/null && { echo "$(date +%H:%M) 前一趟沒收乾淨，收掉"; kill_tag ""; }
    for i in $(seq 1 60); do t=$(cat /sys/class/hwmon/hwmon2/temp1_input); [ $t -le 75000 ] && break; sleep 10; done
    if [ $k = L ]; then ARGS=("B_W_POLICY=drive=$F;reach=$F;carry=$F" B_W_OBJ_ONLY=1); else ARGS=(); fi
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
echo "mission_check done $(date '+%m-%d %H:%M:%S')"
