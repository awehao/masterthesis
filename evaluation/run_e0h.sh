#!/usr/bin/env bash
# E0 住宅完整任務（方法導向計畫 20261127）：策略 M（移動中操作）／S（嚴格停車操作）［H Holistic 之後補］× 格局 × 交通 × CYL_SEED。
# 格局 A＝r2w3（現行）；B＝保留格局（未調參，之後登錄 M8_SCENE_REG）。交通 W＝有行人（task.env D2_WALKERS=1、速度 ×0.75），N＝無行人（D2_WALKERS=0）。
# 格局 A 無行人的 M／S 沿用 W1 一般空間。主批次後每格補到首次成功（e0_summary.py --missing，上限 6；Howard 11/28 只比成功趟）。
# 用法：run_e0.sh <N0> <格局 A|B> <交通 W|N> [種子起=1] [種子迄=10] [策略=MS]
# run_e0h.sh（11/30）＝run_e0b.sh 複本，策略 H 帶完整 HOL_* 旗標；主輪 0 成功的條件不補跑（系統性失敗即結果，避免 6× 重跑），寫入紀錄。
# run_e0b.sh（11/29）＝本檔複本（run_e0.sh 執行中不能改）：格局 B 的覆寫寫死在 LAYB；格局 A 也可用；策略 H 加 HOLISTIC=1：場景登錄、地圖、起點、茶几／抽屜粗先驗、圓柱側、回程完成線，數值＝20261129_m8_house_e0b_scene.json 的 start／priors。
cd "$(dirname "$0")/.."
N=${1:?N0}; LAY=${2:?格局}; TR=${3:?交通}; K0=${4:-1}; K1=${5:-10}; STS=${6:-MS}
R=evaluation/results/e0; mkdir -p "$R"; LOG=$R/e0.log
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
STRICT="PICK_FLOW=0 PICK_PATH=0 DR_PATH=0 B_APP_SYNC=0 D2_BG_CONT=0 PASS_STOW_MOVE=0 D2_BIN_MOVE=0 PARK_STRICT=1"
HX="HOLISTIC=1 HOL_SPCOMP=1 HOL_MOTM=1 HOL_K=4 HOL_ARR_MM=1.0 HOL_ARR_DEG=0.5 HOL_ARR_OUT_MM=2.0 HOL_ARR_OUT_DEG=1.0"   # 11/30 定案（替身 m12s–m15s、Isaac 427 試跑同設定）
LAYB="M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b START=2.9,-4.1,1.5708 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6"
run_one() {   # $1 策略 $2 種子 $3 標記
  local ST=$1 K=$2 TAG=$3
  FREE=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
  [ "$FREE" -lt 8 ] && { echo "$(date +%T) 硬碟剩 ${FREE}G＜8G，停止" >> "$LOG"; exit 0; }
  [ -f "$R/stop" ] && { echo "$(date +%T) stop file" >> "$LOG"; exit 0; }
  [ -f "$R/pause" ] && echo "$(date +%T) pause file：等替身／開發趟" >> "$LOG"
  while [ -f "$R/pause" ]; do sleep 30; done          # 暫停檔：兩趟之間插入替身開發趟（不與 Isaac 同時）
  local EXTRA="CYL_SEED=$K"
  [ "$TR" = "N" ] && EXTRA="$EXTRA D2_WALKERS=0"
  [ "$LAY" = "B" ] && EXTRA="$EXTRA $LAYB"
  [ "$ST" = "S" ] && EXTRA="$EXTRA $STRICT"
  [ "$ST" = "H" ] && EXTRA="$EXTRA $HX"                                # H＝Holistic＋MotM 架構（holistic_qp.py：設定點補償、移動中操作伺服、到達遲滯；其餘旗標同 M）
  local N_=$(( $(cat evaluation/results/*/runs.csv evaluation/results/e0/runs_b_v1_probe.csv evaluation/results/e0h/probe.csv 2>/dev/null | cut -d, -f1 | grep -E "^[0-9]+$" | sort -n | tail -1) + 1 )); [ "$N_" -lt "$N" ] && N_=$N   # 趟號全域連號（所有批次＋試跑）
  while [ -d "evaluation/runs/m8house_d2_unified_$N_" ] || [ -f "evaluation/experiments/20261119_m8_house_d2_unified${N_}_registration.json" ]; do N_=$((N_ + 1)); done
  bash mission/launch/register_isaac.sh "$N_" e0 "E0 $ST×格局$LAY×$([ "$TR" = W ] && echo 有行人 || echo 無行人) CYL_SEED=$K$TAG" "$EXTRA" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) N$N_ 登錄失敗" >> "$LOG"; return; }
  while pgrep -f "[i]saac_m8_house|[i]saac_m0_excite|[r]un_n2_batch.sh|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 30; done
  # shellcheck disable=SC2086
  bash mission/launch/run_isaac.sh "$N_" $EXTRA >> "$LOG" 2>&1 < /dev/null
  local O=mission/logs/isaac_$N_.out
  for i in $(seq 1 600); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
  echo "$(date +%T) N$N_ $ST $LAY $TR seed $K$TAG : $(grep '^rc=' "$O" 2>/dev/null | tail -1)" >> "$LOG"
  echo "$N_,$ST,$LAY,$TR,$K" >> "$R/runs.csv"
  sleep 60
}
echo "$(date +%F_%T) batch e0 N0=$N 格局$LAY 交通$TR seeds=$K0-$K1 策略=$STS git=$(git rev-parse --short HEAD)" >> "$LOG"
for K in $(seq "$K0" "$K1"); do
  ORDER=$(python3 -c "import random;c=list('$STS');random.Random($K*31337+ord('$LAY')*7+ord('$TR')).shuffle(c);print(' '.join(c))")
  for ST in $ORDER; do run_one "$ST" "$K" ""; done
done
NOK=$($PY - "$LAY" "$TR" "$STS" <<'PYEOF'
import sys; sys.path.insert(0, "evaluation"); import e0_summary as E
ok, _ = E.pick_ok([r for r in E.load() if r["src"] == "e0"])
print(sum(1 for c in ok if c[1] == sys.argv[1] and c[2] == sys.argv[2] and c[0] in sys.argv[3]))
PYEOF
)
if [ "${NOK:-0}" -eq 0 ]; then echo "$(date +%T) 格局$LAY 交通$TR 策略$STS 主輪 0 成功 ⇒ 不補跑" >> "$LOG"; else
for ROUND in 1 2 3 4 5; do
  MISS=$($PY evaluation/e0_summary.py --missing | awk -v L="$LAY" -v T="$TR" -v S="$STS" '$2==L && $3==T && index(S,$1)>0')
  [ -z "$MISS" ] && break
  echo "$(date +%T) fill round $ROUND：$(echo "$MISS" | tr '\n' ';')" >> "$LOG"
  while read -r ST _ _ K _; do run_one "$ST" "$K" "（補成功，第 $ROUND 輪）"; done <<< "$MISS"
done
fi
echo "$(date +%F_%T) BATCH DONE e0 格局$LAY 交通$TR：仍缺 $($PY evaluation/e0_summary.py --missing | awk -v L="$LAY" -v T="$TR" -v S="$STS" '$2==L && $3==T && index(S,$1)>0' | wc -l) 格" >> "$LOG"
