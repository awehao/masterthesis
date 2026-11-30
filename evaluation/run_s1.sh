#!/usr/bin/env bash
# S1（選配，方法導向規劃 20261127 §四）：底盤選位成本的貢獻——四類操作在同一組可行候選中只依離目前底盤的距離排序（S1_NEAREST=1，patches/apply_s1_switch.py）。
# 條件同 W1 一般空間 M（r2w3、無行人、CYL_SEED 1–10）；對照＝W1 M 一般空間 10 趟（同一完整任務一趟得四類操作）。任務失敗是結果不補；系統失敗重跑至多 2 次。
cd "$(dirname "$0")/.."
R=evaluation/results/s1; mkdir -p "$R"; LOG=$R/s1.log
nextN() { echo $(( $(cat evaluation/results/e0/runs.csv evaluation/results/w1/runs.csv evaluation/results/w2/runs.csv evaluation/results/e0/runs_b_v1_probe.csv evaluation/results/k1/runs.csv $R/runs.csv 2>/dev/null | cut -d, -f1 | sort -n | tail -1) + 1 )); }
echo "$(date +%F_%T) batch s1 seeds=1-10 git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq 1 10); do
  for TRY in 1 2 3; do
    [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
    FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9); [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G，停止" >> "$LOG"; exit 0; }
    N=$(nextN); EXTRA="CYL_SEED=$K D2_WALKERS=0 S1_NEAREST=1"
    bash mission/launch/register_isaac.sh "$N" s1 "S1 最近可行選位（S1_NEAREST=1）×一般空間 CYL_SEED=$K（第 $TRY 次）" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N 登錄失敗" >> "$LOG"; continue; }
    while pgrep -f "[i]saac_m8_house|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
    # shellcheck disable=SC2086
    bash mission/launch/run_isaac.sh "$N" $EXTRA >> "$LOG" 2>&1 < /dev/null
    O=mission/logs/isaac_$N.out
    for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    RC=$(grep '^rc=' "$O" 2>/dev/null | tail -1)
    echo "$(date +%T) N$N S1 seed $K try $TRY : $RC" >> "$LOG"
    echo "$N,S1,N,$K" >> "$R/runs.csv"
    sleep 60
    SYS=$(env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -c "
import json, os
D='evaluation/runs/m8house_d2_unified_$N'
try:
    wg=(json.load(open(D+'/d2_d2w.json')).get('wg') or {})
except Exception:
    wg={}
wl=open(D+'/world.log',errors='ignore').read() if os.path.exists(D+'/world.log') else ''
print(1 if ('$RC' in ('rc=71','rc=72') or not os.path.exists(D+'/log.npz') or not os.path.exists(D+'/d2_d2w.json') or (wg.get('stop') is None and 'not_ready' in wl)) else 0)" 2>/dev/null || echo 0)   # 系統失敗＝Isaac 啟動卡住／無紀錄／控制器沒有停止原因的 not_ready（控制器有停止原因＝任務失敗，不補）
    [ "$SYS" = "1" ] || break
  done
done
echo "$(date +%F_%T) BATCH DONE s1" >> "$LOG"
