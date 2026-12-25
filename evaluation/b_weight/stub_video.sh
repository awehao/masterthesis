#!/usr/bin/env bash
# 替身成功趟的影片（俯視＋跟車，重播軌跡，不是 Isaac 物理）。要在沒有替身／Isaac／Gazebo 在跑的時候做（對照台在跑可以）。
# 用法：stub_video.sh <TAG> <內容說明> <種子> <輸出資料夾> [要並排比較的影片] [那支的說明]
#   有給比較影片 ⇒ 另做一支上下並排、4 倍速。檔名＝實驗開始時間_成功_內容_種子_TAG_…
set -e
M=/home/howardchen/masterthesis; TAG=$1; NOTE=$2; SD=$3; OUT=$4; CMP=${5:-}; CN=${6:-}
D=$M/evaluation/results/motm_direct/d2; case $OUT in /*) ;; *) OUT=$M/$OUT;; esac; case $CMP in ""|/*) ;; *) CMP=$M/$CMP;; esac   # 相對路徑一律從專案根目錄算（下面會切資料夾）
mkdir -p "$OUT"; cd $M/evaluation
T0=$(stat -c %W "$D/${TAG}.launch.log"); [ "$T0" -gt 0 ] 2>/dev/null || T0=$(stat -c %Y "$D/${TAG}.initpose.log"); ST=$(date -d @$T0 +%Y%m%d_%H%M%S)
F="$OUT/${ST}_成功_${NOTE}_完整住宅任務_種子${SD}_${TAG}_俯視跟車_替身重播.mp4"; W=$(mktemp -d)
env VIDEO_TOP_FOLLOW=1 VIDEO_FOLLOW=1 VIDEO_MISSION=1 D2_DRAWER=1 D2_WALKERS=1 D2_WALKER_SPEED_SCALE=0.75 M8_SCENE_REG=20261121_m8_house_r2w3_scene.json VIDEO_TITLE="${NOTE}｜種子 ${SD}｜替身重播（非 Isaac 物理）" \
  nice -n 10 env -u VIRTUAL_ENV PATH=/usr/local/bin:/usr/bin:/bin /usr/bin/python3 motm_direct/make_d2_replay_video.py results/motm_direct/d2/$TAG $W/a.mp4 > $W/log 2>&1 || { tail -5 $W/log; exit 1; }
nice -n 10 ffmpeg -v error -y -i $W/a.mp4 -c:v libx264 -crf 28 -preset medium -pix_fmt yuv420p "$F" < /dev/null
echo "影片 $F $(du -h "$F" | cut -f1)"
if [ -n "$CMP" ]; then
  G="$OUT/${ST%%_*}_比較_上${CN}_下${NOTE}_完整住宅任務_種子${SD}_俯視跟車_替身重播_4倍速.mp4"
  nice -n 10 ffmpeg -v error -y -i "$CMP" -i "$F" -filter_complex "[0:v]setpts=PTS/4[a];[1:v]setpts=PTS/4[b];[a][b]vstack=inputs=2" -r 20 -c:v libx264 -crf 28 -preset medium -pix_fmt yuv420p "$G" < /dev/null
  echo "比較 $G $(du -h "$G" | cut -f1)"
fi
rm -rf $W
