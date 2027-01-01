#!/usr/bin/env bash
# 用法：bench.sh <輸出名> <種子> <方法;方法> [同時幾趟]；溫度 >86 就暫停，<76 再繼續
cd /home/howardchen/masterthesis; D=後續研究/F_拉開差距的任務/來回換邊_0101/data
env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 nice -n 5 /usr/bin/python3 evaluation/avoid_bench/lockstep.py --fam ${FAM:-hard} --names "${NAMES:-}" --seeds "$2" --methods "$3" --jobs ${4:-8} --out $D/$1.jsonl > $D/$1.txt 2>&1 & K=$!
while kill -0 $K 2>/dev/null; do T=$(cat /sys/class/hwmon/hwmon2/temp1_input); if [ "$T" -gt 86000 ]; then pkill -STOP -P $K; while [ "$(cat /sys/class/hwmon/hwmon2/temp1_input)" -gt 70000 ]; do sleep 2; done; pkill -CONT -P $K; fi; sleep 2; done
env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 後續研究/F_拉開差距的任務/來回換邊_0101/bs.py $D/$1.jsonl
