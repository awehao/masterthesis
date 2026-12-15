#!/usr/bin/env bash
# 12/15：等晚到／GI 驗證批次（chain_val.sh）結束 ⇒ 推送（過濾流程，無模擬時做）⇒ after_fixed.py（固定權重新情境驗證＋啟動段落策略搜尋）
M=/home/howardchen/masterthesis
WAIT_PID=${1:?要給 chain_val.sh 的 PID}
while kill -0 $WAIT_PID 2>/dev/null; do sleep 30; done
echo "val batch ended $(date +%H:%M:%S)"
cd $M && mkdir -p /tmp/claude-1000/s/088362368120/scratchpad/push && PUSH_TMP=/tmp/claude-1000/s/088362368120/scratchpad/push timeout 1200 bash tools/push_filtered.sh 2>&1 | tail -3
echo "push step done $(date +%H:%M:%S)"
sleep 30
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/after_fixed.py
echo "after_fixed done $(date +%H:%M:%S)"
