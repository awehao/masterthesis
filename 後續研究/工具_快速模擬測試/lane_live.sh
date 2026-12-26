#!/usr/bin/env bash
# lane_live.sh <車道 0|1> <清單>：整趟快速模擬，用正式檔案；清單每行：TAG 種子 A|B 行人時間 組 KEY=VAL…
L=$1; LIST=$2; S=/tmp/claude-1000/s/234175212920/scratchpad/new_reach; cd /home/howardchen/masterthesis
OUT="$PWD/後續研究/C_順暢與成功率/stub_合爪不加速_1226"; CNT=$LIST.next; [ -f "$CNT" ] || echo 0 > "$CNT"
[ $L = 0 ] && C=0,8,1,9,2,10,3,11 || C=4,12,5,13,6,14,7,15
while pgrep -f "[/]full_lane.sh $L " > /dev/null; do sleep 1; done
while :; do
  [ -f $LIST.stop ] && break
  i=$(flock $CNT.lock bash -c "n=\$(cat $CNT); echo \$((n+1)) > $CNT; echo \$n"); LN=$(sed -n "$((i+1))p" "$LIST"); [ -z "$LN" ] && { [ -f $LIST.wait ] || break; echo $i > $CNT; sleep 3; continue; }
  read -r TAG SD LAY T0 GRP ARGS <<< "$LN"
  [ -f evaluation/results/motm_direct/d2/${TAG}_stub.json ] && continue
  for k in $(seq 1 90); do [ $(cat /sys/class/hwmon/hwmon2/temp1_input) -le 84000 ] && break; sleep 5; done
  LB=(); [ $LAY = B ] && LB=(LAY=B)
  LANE_CPUS=$C WALL_MAX=700 bash evaluation/b_weight/stub_lane.sh $L "$OUT" $TAG $SD $GRP "${LB[@]}" D2_WALKER_T0=$T0 $ARGS >> $S/seg/full$L.log 2>&1
done
echo "$(date +%T) 車道 $L 做完" >> $S/seg/full$L.log
