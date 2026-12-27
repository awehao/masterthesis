#!/usr/bin/env bash
# 120 份 Gazebo 錄檔（原版 avgz7 A、新版 avgz8 TPA 各 60）離線重播：現在的定位設定 對 修好的，各 2 次。兩條同時跑，只用核心 7、15。
cd /home/howardchen/masterthesis; source /opt/ros/jazzy/setup.bash; source install/setup.bash
O=$PWD/後續研究/D_避障比較/定位修正/重播_120趟.jsonl; export VAR=now,fskip ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=1
one() { grep -q "\"lay\": \"$2\", \"k\": $3, \"B\": \"$4\"" "$O" 2>/dev/null && return; ROS_DOMAIN_ID=$1 timeout 120 /usr/bin/python3 evaluation/avoid_bench/amcl_replay.py "$2" "$3" "$4" "$5" "$O" 6 2 0 200 2>&1 | grep -E '跳掉|Error'; }
L=(); for k in $(seq 1 20); do for l in n1_office n1_bigarena n1_warehouse; do L+=("$l $k avgz8 TPA" "$l $k avgz7 A"); done; done
for j in 0 1; do ( for i in "${!L[@]}"; do [ $((i % 2)) = $j ] && one $((93 + j)) ${L[$i]}; done ) & done; wait; echo 重播完
