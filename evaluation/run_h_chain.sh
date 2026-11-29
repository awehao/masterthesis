#!/usr/bin/env bash
# 11/29 串接（Howard「w1 要跑完」）：E0 格局 A 有行人（run_e0.sh 321 A W）收完 → 套 HOLISTIC 開關（patches/apply_holistic_switch.py；預設關閉）
#   ＋凍結清單加 holistic_qp.py → 替身冒煙 h1s（H、格局 A 一般空間、無行人、種子 1）→ 兩物入盒才放行 → run_w1h.sh；否則 HOLD 等人工判讀。
cd "$(dirname "$0")/.."
R=evaluation/results/w1; LOG=$R/w1.log; D2=evaluation/results/motm_direct/d2; TAG=h1s
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
running() { ps -eo args | awk -v s="$1" '$1=="bash" && $2==s {f=1} END {exit !f}'; }
while running evaluation/run_e0.sh; do sleep 60; done
while pgrep -f "[i]saac_m8_house" > /dev/null; do sleep 30; done
[ -f "$R/stop" ] && exit 0
echo "$(date +%T) h-chain：E0 A 收完；套 HOLISTIC 開關：$($PY evaluation/patches/apply_holistic_switch.py 2>&1 | tail -1)" >> "$LOG"
$PY - <<'EOF' >> "$LOG" 2>&1
p = 'mission/tools/make_registration.py'; s = open(p).read()
if "'evaluation/holistic_qp.py'" not in s:
    old = "files = sorted(set(files))"
    assert s.count(old) == 1
    s = s.replace(old, "files += ['evaluation/holistic_qp.py']   # W1／E0 Holistic 基線（11/29）\n" + old)
    open(p, 'w').write(s)
print('make_registration：凍結清單含 holistic_qp.py')
EOF
echo "$(date +%T) h-chain：替身 Holistic 冒煙 $TAG 起跑" >> "$LOG"
bash mission/launch/run_stub.sh "$TAG" CYL_SEED=1 D2_WALKERS=0 HOLISTIC=1 >> "$LOG" 2>&1 < /dev/null
sleep 60
for i in $(seq 1 280); do pgrep -f "[r]un_d2_stub.sh" > /dev/null || break; sleep 15; done
sleep 60
NB=$($PY -c "import json;d=json.load(open('$D2/${TAG}_stub.json'));print(len(d.get('bin_objs') or []))" 2>/dev/null || echo 0)
echo "$(date +%T) h-chain：替身 $TAG 結束，收納盒物件 $NB；監督末行：$(grep -v saved "$D2/$TAG.sup.log" 2>/dev/null | tail -n 1 | cut -c1-200)" >> "$LOG"
if [ "$NB" -lt 2 ]; then echo "$(date +%T) h-chain：HOLD（替身未兩物收納，不開 W1 H 批次）" >> "$LOG"; exit 0; fi
[ -f "$R/stop" ] && exit 0
N0=$(( $(cat evaluation/results/w1/runs.csv evaluation/results/e0/runs.csv evaluation/results/w2/runs.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 ))
bash evaluation/run_w1h.sh "$N0" 1 10
echo "$(date +%F_%T) h-chain：W1 H 完成" >> "$LOG"
