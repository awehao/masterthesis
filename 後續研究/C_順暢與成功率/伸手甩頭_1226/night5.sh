#!/usr/bin/env bash
# 12/26 晚：等 chain3.sh（Isaac 清單兩輪＋推送）結束 ⇒ (1) 定案版成功趟的俯視＋跟車影片（格局 A 種子 1 優先；組 C25）(2) 再推一次 (3) Gazebo 計畫書 60 條路線跑新版（批次 avgz8、組 TPA；原版已在 avgz7）(4) 結果提交、再推。
# 停：touch ~/.cache/masterthesis_push/night5.stop（每一段開始前看一次；Gazebo 中途停另外 touch evaluation/results/avgz8/stop）
cd /home/howardchen/masterthesis || exit 1
D=$HOME/.cache/masterthesis_push; L=$D/push.log; O="後續研究/C_順暢與成功率/isaac_1226_定案"
say() { echo "$(date '+%m-%d %T') $*" >> "$L"; }
halt() { [ -f "$D/night5.stop" ] && { say "night5 停：$1 之前"; exit 0; }; }
while pgrep -f '^bash .*masterthesis_push/chain3.sh' > /dev/null || pgrep -f '^bash tools/push_after.sh' > /dev/null; do sleep 20; done
[ -f "$O/stop" ] && { say "Isaac 清單被停，night5 不接著做"; exit 0; }
halt 影片
N=$(/usr/bin/python3 -I - "$O/isaac.jsonl" <<'P'
import json,sys
R=[json.loads(l) for l in open(sys.argv[1]) if l.strip()]
R=[r for r in R if r.get('group') in ('C25',) and r.get('lay')=='A' and r.get('verdict')=='OK' and r.get('run')]
R.sort(key=lambda r:(r['seed']!=1,r['run'])); print(R[0]['run'] if R else '')
P
)
if [[ "$N" =~ ^[0-9]+$ ]]; then
  say "開始做影片：第 $N 趟"
  if env -u VIRTUAL_ENV PATH=$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin bash mission/launch/make_videos.sh "$N" 成功 "Isaac大房子有行人新版定案_夾著筆推回抽屜_第${N}趟" >> "$L" 2>&1; then
    P=mission/logs/replay_$N; ok=1; F=()
    for v in top follow; do
      f=$(ls -t 第八次進度報告素材/影片/*第${N}趟_${v}_實錄重播.mp4 2>/dev/null | head -1); n=$(ls "$P" | grep -c "^${v}_"); s=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f" 2>/dev/null)
      awk -v n="$n" -v s="$s" 'BEGIN{d=n/10-s; if(d<0)d=-d; exit !(n>0 && d<=1)}' || ok=0; F+=("$f")
    done
    if [ $ok = 1 ]; then
      rm -rf "/home/howardchen/masterthesis/mission/logs/replay_${N:?}"; say "影片完成，圖片已清掉：${F[*]}"
      git add "${F[@]}" && git commit -q -m "影片：新版定案第 $N 趟（俯視、跟車）" -- "${F[@]}"
      bash tools/push_after.sh 999999999 "$L"
    else say "影片長度對不上，圖片保留在 $P"; fi
  else say "影片失敗"; fi
else say "沒有可以做影片的定案版成功趟"; fi
halt Gazebo
while pgrep -f '[i]saac_m8_house|[s]tub_isaac_d2.py|[l]ane_live.sh' > /dev/null; do sleep 20; done
say "Gazebo 60 條路線開始（新版導航，6 條車道）"
env -u VIRTUAL_ENV PATH=$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin bash evaluation/avoid_bench/run_gz_par.sh avgz8 n1_office,n1_bigarena,n1_warehouse 1 20 TPA 6 > "$D/avgz8.out" 2>&1
n=$(ls evaluation/results/avgz8/*_TPA.csv 2>/dev/null | wc -l); say "Gazebo 結束：$n/60 個結果檔"
git add evaluation/results/avgz8 && git commit -q -m "Gazebo 計畫書 60 條路線：新版導航（批次 avgz8）" -- evaluation/results/avgz8
bash tools/push_after.sh 999999999 "$L"
say "night5 全部結束"
