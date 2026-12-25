#!/usr/bin/env bash
# 同一顆種子、兩組都成功的 Isaac 趟，做「左＝基準組、右＝新版」並排影片（上排俯視、下排跟車，4 倍速）。會開 Isaac 重播，不能和實跑同時；一對約 30 分鐘。
# 用法：isaac_pair_video.sh <isaac.jsonl> <基準組> <新組> <輸出資料夾> [種子；不給＝最小的那顆]
cd /home/howardchen/masterthesis; J=$1; A=$2; B=$3; OUT=$4; SD=${5:-}
R=$(python3 - "$J" "$A" "$B" "$SD" <<'PY'
import json, sys
f, a, b, sd = sys.argv[1:5]; D = {}
for l in open(f):
    r = json.loads(l)
    if r.get('verdict') == 'OK': D.setdefault(r['seed'], {})[r['group']] = (r['run'], r.get('mission_s'))
for s in sorted(D):
    if a in D[s] and b in D[s] and (not sd or int(sd) == s): print(s, *D[s][a], *D[s][b]); break
PY
)
[ -z "$R" ] && { echo "還沒有兩組都成功的種子"; exit 0; }
read -r S NA TA NB TB <<< "$R"; mkdir -p "$OUT"; V=第八次進度報告素材/影片
G="$OUT/$(date +%Y%m%d)_比較_左${A}_右${B}_Isaac完整住宅任務_種子${S}_第${NA}與${NB}趟_實錄重播_4倍速.mp4"
[ -f "$G" ] && { echo "已有 $G"; exit 0; }
for x in "$NA:$A" "$NB:$B"; do n=${x%%:*}; g=${x##*:}; ls $V/*Isaac種子${S}_第${n}趟_${g}_top_實錄重播.mp4 > /dev/null 2>&1 || bash mission/launch/make_videos.sh "$n" 成功 "Isaac種子${S}_第${n}趟_${g}" 2>&1 | tail -2; done
f() { ls $V/*Isaac種子${S}_第$1趟_$2_$3_實錄重播.mp4 2> /dev/null | tail -1; }
FT=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
NMA=${NAME_A:-原本}; NMB=${NAME_B:-新版}
P() { echo "[$1:v]setpts=PTS/4,scale=800:450,tpad=stop_mode=clone:stop_duration=60$2[v$1]"; }
L() { echo ",drawtext=fontfile=$FT:text='$1':x=16:y=12:fontsize=26:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8"; }
D=$(python3 -c "print(round((max(float('${TA:-0}'),float('${TB:-0}'))+4)/4,1))")
nice -n 5 ffmpeg -loglevel error -y -i "$(f $NA $A top)" -i "$(f $NB $B top)" -i "$(f $NA $A follow)" -i "$(f $NB $B follow)" -filter_complex \
"$(P 0 "$(L "$NMA　整趟 ${TA} 秒　4 倍速")");$(P 1 "$(L "$NMB　整趟 ${TB} 秒　4 倍速")");$(P 2 "");$(P 3 "");[v0][v1][v2][v3]xstack=inputs=4:layout=0_0|w0_0|0_h0|w0_h0[o]" -map "[o]" -t $D -r 20 ${FFX:-} -c:v libx264 -crf 27 -preset medium -pix_fmt yuv420p "$G" < /dev/null
ls -la "$G" | cut -c30-
