#!/usr/bin/env bash
# 12/15：等 chain_after.sh（固定權重驗證＋啟動段落策略搜尋）結束、再等段落策略搜尋結束 ⇒ rl_prepare（基準倍率換算）⇒ rl_loop（SAC，可接續）
M=/home/howardchen/masterthesis; R=$M/後續研究/B_學習式權重/rl_1
WAIT_PID=${1:?要給 chain_after.sh 的 PID}
while kill -0 $WAIT_PID 2>/dev/null; do sleep 60; done
echo "chain_after ended $(date '+%m-%d %H:%M:%S')"
sleep 120
while ps -eo args | grep -q "[s]earch_fixed.py .*search_policy_1"; do sleep 60; done
echo "policy search ended $(date '+%m-%d %H:%M:%S')"
sleep 60
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 evaluation/b_weight/rl_prepare.py $R
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/rl_loop.py $R --episodes 400
echo "rl_loop exited $(date '+%m-%d %H:%M:%S')"
