#!/usr/bin/env python3
"""第 33 頁：代表案例之跟車視角重播影片。

12/07 晚 Howard「33代表案例我想放受限空間的」⇒ 資料改為受限空間、移動中操作、第 1 組物件位置的完成紀錄
（evaluation/runs/m8house_d2_unified_241，論文圖 4.5 同一筆；完整任務 325.1 s；無行人）。
原格局一有行人版（第 321 趟，論文 4.5.3 節代表案例）見 git 歷史與 舊版/。
影格：算圖_代表案例.sh（經 啟動代表案例算圖.sh 在 Isaac 互斥鎖與溫度守護下執行）以既有 isaac_m8_house_d2_replay.py
依狀態紀錄逐格擺位算圖，非物理重跑、不跑控制；每 16 物理步（0.16 s）一格，自全身控制接手（t＝34.96 s）起。
本程式：取跟車視角影格，每 2 格取 1 格、25 fps ⇒ 8 倍速；上方字幕列標示操作階段（事件規則與顏色同論文圖 4.8，
區間來源 右_受限空間代表案例全身運動_來源.json）與任務時間；任務結束（325.1 s）後停 3 秒顯示「完成」。
輸出：左_代表案例_跟車重播.mp4、左_代表案例_封面.png、影片來源.json。
執行：env -u VIRTUAL_ENV nice -n 15 /usr/bin/python3 產生代表案例影片.py <影格資料夾>
"""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
FRAMES = Path(sys.argv[1])
RUN = ROOT / "evaluation/runs/m8house_d2_unified_241"
PH_SRC = HERE / "右_受限空間代表案例全身運動_來源.json"
COL = {"開門": "#c07a1c", "取放圓柱": "#7a5aa6", "抽屜取筆": "#b03a2e", "關抽屜": "#d0679a", "回程關門": "#8a5a10"}
STEP, FPS, HOLD_S, POSTER_TAU = 2, 25, 3.0, 85.0
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

meta = json.loads((FRAMES / "replay_meta.json").read_text())
assert meta["run"] == RUN.name and meta["every"] == 16, meta["run"]
ev = json.loads((RUN / "d2_d2w.json").read_text())["events"]
t0 = next(e["t"] for e in ev if e["what"] == "d2_takeover")
src_ph = json.loads(PH_SRC.read_text())
assert src_ph["run_dir"] == str(RUN.relative_to(ROOT))
PHASES = [(a, b, n) for n, (a, b) in src_ph["phases_s"].items()]
T_END = src_ph["mission_s"]
sub = [f for f in meta["frames"] if f["t"] - t0 <= T_END + 1e-6][::STEP]
SPEED = STEP * 16 * 0.01 * FPS
assert abs(SPEED - 8.0) < 1e-9, SPEED

f_lab = ImageFont.truetype(FONT_B, 27, index=3)
f_txt = ImageFont.truetype(FONT, 25, index=3)
f_small = ImageFont.truetype(FONT, 19, index=3)


def overlay(im, tau, done=False):
    im = im.convert("RGB")
    W, H = im.size
    bar = Image.new("RGBA", (W, 58), (20, 24, 28, 128))
    im.paste(bar, (0, 0), bar)
    d = ImageDraw.Draw(im)
    if done:
        lab, col = "完成", "#2B6CB0"
    else:
        hit = [(n, COL[n]) for a, b, n in PHASES if a <= tau < b]
        lab, col = hit[0] if hit else ("行進", "#8A939B")
    d.rounded_rectangle((22, 17, 46, 41), radius=5, fill=col, outline="white", width=2)
    d.text((58, 29), lab, font=f_lab, fill="white", anchor="lm")
    tt = f"任務時間 {min(tau, T_END):5.1f} s"
    d.text((W - 22, 29), tt, font=f_txt, fill="white", anchor="rm")
    x_sp = W - 22 - d.textlength(tt, font=f_txt) - 26
    d.text((x_sp, 30), f"{SPEED:.0f} 倍速播放", font=f_small, fill=(215, 220, 225), anchor="rm")
    return im


out_mp4 = HERE / "左_代表案例_跟車重播.mp4"
out_png = HERE / "左_代表案例_封面.png"
pf = min(meta["frames"], key=lambda f: abs(f["t"] - t0 - POSTER_TAU))
overlay(Image.open(FRAMES / f"follow_{pf['n']:05d}.png"), pf["t"] - t0).save(out_png)

first = Image.open(FRAMES / f"follow_{sub[0]['n']:05d}.png")
W, H = first.size
ff = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                       "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-threads", "2", "-preset", "slow",
                       "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_mp4)], stdin=subprocess.PIPE)
last = None
for f in sub:
    last = Image.open(FRAMES / f"follow_{f['n']:05d}.png")
    ff.stdin.write(overlay(last, f["t"] - t0).tobytes())
hold = overlay(last, T_END, done=True).tobytes()
for _ in range(int(HOLD_S * FPS)):
    ff.stdin.write(hold)
ff.stdin.close()
assert ff.wait() == 0
src = dict(note="代表案例：受限空間、移動中操作、第 1 組物件位置（論文圖 4.5 同一筆），完整任務 325.1 s，無行人；Isaac Sim 依狀態紀錄逐格擺位算圖之跟車視角，非物理重跑",
           run_dir=str(RUN.relative_to(ROOT)), takeover_t=t0, mission_s=T_END,
           frames_meta=dict(every_physics_steps=16, n_rendered=len(meta["frames"]), n_used=len(sub), step=STEP),
           render=["資格考簡報/逐頁內容/第33頁/啟動代表案例算圖.sh", "資格考簡報/逐頁內容/第33頁/算圖_代表案例.sh",
                   "evaluation/isaac_m8_house_d2_replay.py（未修改）"],
           phases=dict(source=str(PH_SRC.relative_to(ROOT)), intervals_s=src_ph["phases_s"], rule=src_ph["phase_rule"]),
           speed=SPEED, fps=FPS, hold_s=HOLD_S, poster_tau=round(pf["t"] - t0, 2),
           shown=["跟車視角整機（底盤、手臂、夾爪、車尾收納盒）", "門扇（紀錄門角）", "抽屜（紀錄位姿）", "受限空間新增方盒"],
           sha256={"log.npz": hashlib.sha256((RUN / "log.npz").read_bytes()).hexdigest()})
(HERE / "影片來源.json").write_text(json.dumps(src, ensure_ascii=False, indent=2))
print(out_mp4, out_mp4.stat().st_size, "bytes,", len(sub) + int(HOLD_S * FPS), "frames")
