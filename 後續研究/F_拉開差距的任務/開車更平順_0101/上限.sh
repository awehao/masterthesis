# 第 1 步：車的加速度上限調低，會不會比較常碰到人。標準在 README（跑之前寫的）
cd /home/howardchen/masterthesis; A="np-hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50"; M="topo@BACK=0.2,PAD=0.12:$A"; D=後續研究/F_拉開差距的任務/開車更平順_0101/data; mkdir -p $D
env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 nice -n 5 /usr/bin/python3 evaluation/avoid_bench/lockstep.py --fam hard --names start,home --seeds ${1:-1001-1200} --methods "$M-cup;$M-cup-amx10;$M-cup-amx15;$M-cup-amx20" --jobs 8 --out $D/${2:-上限}.jsonl > $D/${2:-上限}.txt 2>&1 & K=$!
while kill -0 $K 2>/dev/null; do T=$(cat /sys/class/hwmon/hwmon2/temp1_input); if [ "$T" -gt 86000 ]; then pkill -STOP -P $K; while [ "$(cat /sys/class/hwmon/hwmon2/temp1_input)" -gt 70000 ]; do sleep 2; done; pkill -CONT -P $K; fi; sleep 2; done
