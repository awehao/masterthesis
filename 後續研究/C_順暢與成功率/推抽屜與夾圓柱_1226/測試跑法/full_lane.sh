#!/usr/bin/env bash
# 用法：full_lane.sh <車道> <清單>；每行：TAG 種子 A|B 行人時間 KEY=VAL...（整趟快速模擬；用測試版檔案）
L=$1; LIST=$2; S=/tmp/claude-1000/s/234175212920/scratchpad/new_reach; WS=/home/howardchen/masterthesis; cd $WS
OUT="$WS/後續研究/C_順暢與成功率/stub_合爪不加速_1226"; CNT=$LIST.next; [ -f "$CNT" ] || echo 0 > "$CNT"
[ $L = 0 ] && C=0,8,1,9,2,10,3,11 || C=4,12,5,13,6,14,7,15
while :; do
  [ -f $LIST.stop ] && break
  i=$(flock $CNT.lock bash -c "n=\$(cat $CNT); echo \$((n+1)) > $CNT; echo \$n"); LN=$(sed -n "$((i+1))p" "$LIST"); [ -z "$LN" ] && break
  read -r TAG SD LAY T0 ARGS <<< "$LN"
  [ -f evaluation/results/motm_direct/d2/${TAG}_stub.json ] && continue
  for k in $(seq 1 90); do [ $(cat /sys/class/hwmon/hwmon2/temp1_input) -le 84000 ] && break; sleep 5; done
  LB=(); [ $LAY = B ] && LB=(LAY=B)
  LANE_CPUS=$C PYTHONPATH=$S/hook NEW_MODS=${MODS:-door_pick_ctrl=$S/ctrl_v6.py} WALL_MAX=700 bash ${LAUNCH:-$S/stub_lane_t.sh} $L "$OUT" $TAG $SD ${GRP:-C21} "${LB[@]}" D2_WALKER_T0=$T0 $ARGS >> $S/seg/full$L.log 2>&1
done
echo "$(date +%T) 車道 $L 做完" >> $S/seg/full$L.log
