#!/usr/bin/env bash
# 12/16：等放置位置檢查（chain_place.sh PID）結束 ⇒ 補跑整趟比較失敗格 bm_O_s3（原權重抽屜拉不到位）⇒ bm_O_s3b
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
P=${1:?chain_place PID}
while kill -0 $P 2>/dev/null; do sleep 20; done
sleep 30
cd $M && KS=O SUF=b bash evaluation/b_weight/mission_check.sh $B/mission_check_1 3 >> $B/mission_check_1/check.log 2>&1
