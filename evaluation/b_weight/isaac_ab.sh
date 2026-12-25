#!/usr/bin/env bash
# 12/25 Isaac 多組設定交錯實跑（組的定義讀 mission_one.sh 同一行，兩邊不會不一致）。
# 用法：OUT=<資料夾> [LAY=B] isaac_ab.sh <組,組,…> <種子,種子,…> [登錄用的替身 TAG]
# LAY=B＝格局 B（起點、家具、行人路線都不同；場景參數同 E0 的 run_e0b.sh），不同格局要用不同的 OUT。
# 每個種子各組跑一趟，組的先後逐種子輪替；失敗不在這裡重跑（成功率要算第一次）。$OUT/stop 存在 ⇒ 下一趟前停。
# 結果一行一趟：$OUT/isaac.jsonl（seed_batch_analyze 的判定＋組別）。
M=/home/howardchen/masterthesis; cd $M; OUT=${OUT:?要給 OUT}; IFS=, read -ra KS <<< "$1"; IFS=, read -ra SS <<< "$2"; TAG=${3:-c6}
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"; mkdir -p "$OUT"; i=0
LAYB=(M8_SCENE_REG=20261129_m8_house_e0b_scene.json M8_MAP=mission_house_e0b START=2.9,-4.1,1.5708 B_PICK_PRIOR=-1.0,4.4,3.1416 B_DR_PRIOR=3.5,10.6,0.0 CYL_SIDE=east PICK_RET_Y_MAX=-3.6)
case "${LAY:=A}" in A|B);; *) echo "格局只有 A、B"; exit 1;; esac
for s in "${SS[@]}"; do
  for j in $(seq 0 $((${#KS[@]} - 1))); do
    K=${KS[$(((i + j) % ${#KS[@]}))]}
    [ -f "$OUT/stop" ] && { echo "$(date +%T) stop"; exit 0; }
    [ "$(df -BG --output=avail / | tail -1 | tr -dc 0-9)" -lt 8 ] && { echo "$(date +%T) 硬碟剩不到 8 GB，停"; exit 0; }
    grep -q "\"group\": \"$K\", \"seed\": $s," "$OUT/isaac.jsonl" 2>/dev/null && { echo "$K 種子 $s 已有，略過"; continue; }   # 中斷後接續
    ARGS=(); eval "$(grep -E "^  $K\) ARGS=" evaluation/b_weight/mission_one.sh | sed -E 's/^  [A-Za-z0-9]+\) //; s/;;.*$//')"
    [ "$K" != O ] && [ ${#ARGS[@]} -eq 0 ] && { echo "找不到組 $K"; exit 1; }
    [ "$LAY" = B ] && ARGS+=("${LAYB[@]}")
    N=$(( $(ls -d evaluation/runs/m8house_d2_unified_* evaluation/experiments/20261119_m8_house_d2_unified*_registration.json | grep -oE 'unified_?[0-9]+' | tr -dc '0-9\n' | sort -n | tail -1) + 1 )); [ $N -lt 550 ] && N=550
    bash mission/launch/register_isaac.sh $N "$TAG" "避障與順暢比較 $K 格局 $LAY 種子 $s" "CYL_SEED=$s ${ARGS[*]}" > /dev/null 2>&1 < /dev/null || { echo "$(date +%T) $N 登錄失敗"; exit 1; }
    while pgrep -f "[i]saac_m8_house|[r]un_omnibot_dynamic.sh|[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
    echo "$(date +%T) 第 $N 趟 $K 格局 $LAY 種子 $s 開始"
    bash mission/launch/run_isaac.sh $N CYL_SEED=$s "${ARGS[@]}" < /dev/null 2>&1 | tail -1
    O=mission/logs/isaac_$N.out
    for w in $(seq 1 540); do [ -f "$O" ] && grep -q "^rc=" "$O" && break; sleep 10; done
    sleep 5
    $PY - $N "$K" $s "$OUT/isaac.jsonl" <<'PYEOF'
import json, sys
sys.path.insert(0, '第八次進度報告素材/產生程式')
import seed_batch_analyze as SA
N, K, s, f = int(sys.argv[1]), sys.argv[2], int(sys.argv[3]), sys.argv[4]
try:
    a = SA.analyze(N)
except Exception as e:                                                # noqa: BLE001
    a = dict(run=N, verdict='分析失敗 %r' % e)
a.pop('seed', None)
open(f, 'a').write(json.dumps(dict(group=K, seed=s, **a), ensure_ascii=False) + '\n')
print('第 %d 趟 %s 種子 %d：%s，任務 %s s，離行人最近（中心）%s m，左右／車頭來回 %s／%s' % (N, K, s, a.get('verdict'), a.get('mission_s'), a.get('walk_dmin'), a.get('lat_flips'), a.get('yaw_flips')))
PYEOF
    sleep 30
  done
  i=$((i + 1))
done
echo "isaac_ab 完成 $(date '+%m-%d %H:%M:%S')"
