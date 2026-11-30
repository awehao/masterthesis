#!/usr/bin/env bash
# Wait for an idle slot; never terminate or change an existing experiment.
set -euo pipefail
WS="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$WS"
export GUARD_RUNS_DIR="$WS/第八次進度報告素材/資料/20261130_影片製作"
export RUN_ID=render_w1_241_follow
export ROS_DOMAIN_ID=98
export VIDEO_FRAMES=/tmp/m8_video_20261130.yurAPH/w1_241_frames
export RUNNER="$WS/第八次進度報告素材/產生程式/render_w1_restricted_follow_241.sh"
DEST="$WS/第八次進度報告素材/影片/20261130_住宅格局與受限空間/W1_受限空間_3D整機跟拍_4倍速.mp4"
test ! -e "$DEST"
for attempt in $(seq 1 240); do
  set +e
  bash evaluation/run_guarded_v3.sh
  rc=$?
  set -e
  if [ "$rc" = 0 ]; then
    break
  fi
  if [ "$rc" != 95 ]; then
    echo "重播未完成，rc=$rc；保留紀錄，不自動重跑。"
    exit "$rc"
  fi
  echo "等待既有 Isaac 工作釋放互斥鎖（$attempt/240）；不打斷它。"
  sleep 15
done
test -s "$VIDEO_FRAMES/replay_meta.json"
ffmpeg -hide_banner -loglevel error -n -framerate 25 -i "$VIDEO_FRAMES/follow_%05d.png" \
  -vf "drawbox=x=0:y=0:w=iw:h=65:color=black@0.48:t=fill,drawtext=fontfile=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc:text='受限空間整機任務驗證｜移動中操作｜種子 1｜4倍速':fontsize=25:fontcolor=white:x=22:y=18,drawbox=x=0:y=ih-42:w=iw:h=42:color=black@0.48:t=fill,drawtext=fontfile=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc:text='Isaac 第241趟狀態紀錄重播｜非重新執行任務':fontsize=19:fontcolor=white:x=22:y=h-33" \
  -c:v libx264 -threads 2 -preset fast -crf 20 -pix_fmt yuv420p -movflags +faststart "$DEST"
python3 -c 'import json,sys;from pathlib import Path;p=Path(sys.argv[1]);m=json.loads((Path(sys.argv[2])/"replay_meta.json").read_text());m.update(scene="evaluation/experiments/20261128_m8_house_r2w3c_scene.json",drawer_pose="Recorded pose_true, including actual mounting offset.",simulation_speed=4,selection="W1 M / restricted C / seed 1, run 241, complete successful example.",scene_provenance="Restricted scene and obstacle files match commit 39b0a268c; they were omitted from run-241 freeze, but named in its registration and sim.log.",scope="Replay of existing measured states; no new mission run; ideal attachments in source experiment.");p.with_suffix(".json").write_text(json.dumps(m,ensure_ascii=False,indent=2))' "$DEST" "$VIDEO_FRAMES"
echo "已完成：$DEST"
