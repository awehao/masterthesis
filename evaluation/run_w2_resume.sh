#!/usr/bin/env bash
# 11/29 14:10：07:51 硬碟滿使 W2 停在第 316 趟 ⇒ 清出空間後接續：種子 6–10（N317 起）→ 補系統失敗。
cd "$(dirname "$0")/.."
echo "$(date +%F_%T) resume w2（硬碟滿中斷）：run_w2.sh 317 6 10 → run_w2_fill.sh" >> evaluation/results/w2/w2.log
bash evaluation/run_w2.sh 317 6 10 < /dev/null
bash evaluation/run_w2_fill.sh < /dev/null
