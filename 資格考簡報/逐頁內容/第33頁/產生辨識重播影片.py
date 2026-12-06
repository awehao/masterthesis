#!/usr/bin/env python3
"""第 33 頁：代表案例之「跟車視角＋手腕相機＋遮罩辨識」重播影片（兩筆代表案例各一支）。

12/07 Howard：「感覺還是要有動態障礙物的版本 然後 希望還加上鏡頭跟遮罩辨識畫面」「代表案例那一頁放兩個影片就好」
「我要受限空間 跟有動態障礙物兩者都要有辨識畫面」⇒ 兩支影片：
  restricted：受限空間、移動中操作、第 1 組物件位置（論文圖 4.5 同一筆，325.1 s，無行人）
  walkers   ：格局一有行人、移動中操作（論文 4.5.3 節代表案例，343.8 s）
畫面：上＝跟車視角（1280×720，字幕列標操作階段、倍速、任務時間）；下左＝手腕相機畫面；下右＝遮罩辨識（640×480 各一；
偵測器原始輸出風格：逐實例半透明遮罩＋外框＋模型輸出之英文類別名與信心分數）。
影格來源：跟車視角＝算圖_代表案例.sh（舊版 git 歷史有第 321 趟參數）；相機＝算圖_相機視角*.sh（重播_相機視角.py），
皆依實驗狀態紀錄逐格擺位後於 Isaac Sim 算圖（實驗當時未存影像），非物理重跑；時間格點相同（每 0.16 s 一格）。
遮罩：以實驗所用同一 Mask R-CNN 權重（evaluation/house_seg_ckpt/run3/best.pth）對重播的手腕相機畫面推論，
分數門檻同實驗（house_seg.SCORE_T）；並與實驗紀錄 frames_meta.json 中當時線上辨識的類別與分數逐格比對，結果寫入來源檔。
執行（需 torch，用 .venv-dl0）：
  nice -n 10 .venv-dl0/bin/python -I 產生辨識重播影片.py restricted <跟車影格資料夾> <相機影格資料夾>
"""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "evaluation"))
import house_seg as HS                                                    # noqa: E402

CASE, FOLLOW, CAMF = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
CASES = dict(
    restricted=dict(run="m8house_d2_unified_241", ph=HERE / "右_受限空間代表案例全身運動_來源.json",
                    out="左_受限空間_辨識重播", poster_tau=75.2,
                    note="受限空間、移動中操作、第 1 組物件位置（論文圖 4.5 同一筆），完整任務 325.1 s，無行人"),
    walkers=dict(run="m8house_d2_unified_321", ph=ROOT / "預口試論文/第四章_最新實驗重整版/figsrc/ch04/e0_representative_motion_來源.json",
                 out="右_有行人_辨識重播", poster_tau=95.0,
                 note="格局一有行人、移動中操作（論文 4.5.3 節代表案例），完整任務 343.8 s"),
)
C = CASES[CASE]
RUN = ROOT / "evaluation/runs" / C["run"]
COL = {"開門": "#c07a1c", "取放圓柱": "#7a5aa6", "抽屜取筆": "#b03a2e", "關抽屜": "#d0679a", "回程關門": "#8a5a10"}
SEG_COL = {"door_leaf": (0, 194, 255), "door_handle": (255, 56, 56), "cylinder": (61, 219, 134),   # Ultralytics YOLO 預設色盤
           "drawer_front": (132, 56, 255), "drawer_handle": (255, 157, 31), "pen": (255, 55, 199)}
SEG_ZH = {"door_leaf": "門扇", "door_handle": "門把", "cylinder": "圓柱", "drawer_front": "抽屜面板",
          "drawer_handle": "抽屜把手", "pen": "筆"}
STEP, FPS, HOLD_S = 2, 25, 3.0
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

mf = json.loads((FOLLOW / "replay_meta.json").read_text())
PREVIEW = os.environ.get("PREVIEW_N")                                   # 試看單格：PREVIEW_N=<格號>，第 4 個參數為輸出 png
if not PREVIEW:
    mc = json.loads((CAMF / "replay_meta.json").read_text())
    assert mf["run"] == mc["run"] == RUN.name and mf["every"] == mc["every"] == 16
    assert [round(f["t"], 4) for f in mf["frames"]] == [round(f["t"], 4) for f in mc["frames"]], "兩組影格時間格點不同"
ev = json.loads((RUN / "d2_d2w.json").read_text())["events"]
t0 = next(e["t"] for e in ev if e["what"] == "d2_takeover")
src_ph = json.loads(C["ph"].read_text())
PHASES = [(a, b, n) for n, (a, b) in src_ph["phases_s"].items()]
T_END = {"restricted": 325.1, "walkers": 343.8}[CASE]
if "mission_s" in src_ph:
    assert abs(src_ph["mission_s"] - T_END) < 1e-6
sub = [f for f in mf["frames"] if f["t"] - t0 <= T_END + 1e-6][::STEP]
SPEED = STEP * 16 * 0.01 * FPS
assert abs(SPEED - 8.0) < 1e-9

f_lab = ImageFont.truetype(FONT_B, 38, index=3)
f_txt = ImageFont.truetype(FONT, 34, index=3)
f_small = ImageFont.truetype(FONT, 27, index=3)
f_chip = ImageFont.truetype(FONT_B, 26, index=3)
f_seg = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22)
BAR = 72


def top_bar(im, tau, done=False):
    im = im.convert("RGB")
    W, _ = im.size
    bar = Image.new("RGBA", (W, BAR), (20, 24, 28, 140))
    im.paste(bar, (0, 0), bar)
    d = ImageDraw.Draw(im)
    if done:
        lab, col = "完成", "#2B6CB0"
    else:
        hit = [(n, COL[n]) for a, b, n in PHASES if a <= tau < b]
        lab, col = hit[0] if hit else ("行進", "#8A939B")
    d.rounded_rectangle((22, 20, 54, 52), radius=6, fill=col, outline="white", width=2)
    d.text((68, BAR / 2), lab, font=f_lab, fill="white", anchor="lm")
    tt = f"任務時間 {min(tau, T_END):5.1f} s"
    d.text((W - 22, BAR / 2), tt, font=f_txt, fill="white", anchor="rm")
    x_sp = W - 22 - d.textlength(tt, font=f_txt) - 28
    d.text((x_sp, BAR / 2 + 1), f"{SPEED:.0f} 倍速播放", font=f_small, fill=(215, 220, 225), anchor="rm")
    return im


def chip(im, text):
    d = ImageDraw.Draw(im, "RGBA")
    w = d.textlength(text, font=f_chip)
    d.rounded_rectangle((8, 480 - 50, 8 + w + 20, 480 - 10), radius=7, fill=(20, 24, 28, 170))   # 面板名稱放左下，不擋偵測框
    d.text((18, 480 - 30), text, font=f_chip, fill="white", anchor="lm")
    return im


def edge(m):
    e = np.zeros_like(m)
    e[1:, :] |= m[1:, :] != m[:-1, :]
    e[:, 1:] |= m[:, 1:] != m[:, :-1]
    return e & m


def seg_panel(rgb, pr):
    """偵測器原始輸出風格（12/07 Howard「遮罩上面顯示得很不像真的 那個字 我想要攝像頭實際看到的像 yolo 那種感覺」）：
    原始相機畫面上逐個實例畫半透明遮罩＋外框，框左上角標模型輸出的類別名稱與信心分數（英文，與模型輸出相同）。"""
    base = rgb.astype(float).copy()
    inst = sorted(((c, d_) for c in pr for d_ in pr[c]), key=lambda x: -int(x[1]["mask"].sum()))   # 大面積先畫
    for c, d_ in inst:
        m = d_["mask"]
        base[m] = 0.6 * base[m] + 0.4 * np.array(SEG_COL[c], float)
    im = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    for c, d_ in inst:
        x0, y0, x1, y1 = [int(round(v)) for v in d_["box"]]
        col = SEG_COL[c]
        d.rectangle((x0, y0, x1, y1), outline=col, width=3)
        t = f"{c} {d_['score']:.2f}"
        tw = int(d.textlength(t, font=f_seg)) + 10
        ty = y0 - 30 if y0 >= 30 else y0                              # 框頂貼邊時標籤放框內
        tx = min(max(x0, 0), 640 - tw)
        d.rectangle((tx, ty, tx + tw, ty + 30), fill=col)
        d.text((tx + 5, ty + 15), t, font=f_seg, fill="white", anchor="lm")
    return chip(im, "遮罩辨識")


def frame(f, tau, model, done=False):
    top = top_bar(Image.open(FOLLOW / f"follow_{f['n']:05d}.png"), tau, done)
    rgb = np.asarray(Image.open(CAMF / f"wrist_{f['n']:05d}.png"))[:, :, :3].copy()
    pr = HS.predict(model, rgb)
    out = Image.new("RGB", (1280, 1200), "white")
    out.paste(top, (0, 0))
    out.paste(chip(Image.fromarray(rgb), "手腕相機"), (0, 720))
    out.paste(seg_panel(rgb, pr), (640, 720))
    return out, pr


model = HS.load_model(str(ROOT / "evaluation/house_seg_ckpt/run3/best.pth"))
if PREVIEW:
    f_ = mf["frames"][int(PREVIEW)]
    frame(f_, f_["t"] - t0, model)[0].save(sys.argv[4])
    sys.exit(0)
online = [x for x in json.loads((RUN / "frames_meta.json").read_text())["frames"] if x.get("src") == "wrist" and x.get("seg")]
t_on = np.array([x["t_obs"] for x in online])

out_mp4 = HERE / f"{C['out']}.mp4"
out_png = HERE / f"{C['out']}_封面.png"
pf = min(mf["frames"], key=lambda f: abs(f["t"] - t0 - C["poster_tau"]))
frame(pf, pf["t"] - t0, model)[0].save(out_png)

ff = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                       "-s", "1280x1200", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-threads", "2", "-preset", "slow",
                       "-crf", "22", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_mp4)], stdin=subprocess.PIPE)
cmp_ = dict(n=0, same_set=0, score_diff=[], seen={})
last = None
for f in sub:
    im, pr = frame(f, f["t"] - t0, model)
    ff.stdin.write(im.tobytes())
    last = f
    for c in pr:
        cmp_["seen"][c] = cmp_["seen"].get(c, 0) + 1
    j = int(np.argmin(np.abs(t_on - f["t"])))
    if abs(t_on[j] - f["t"]) <= 0.10:                                    # 線上辨識在 0.10 s 內有一筆才比
        on = online[j]["seg"].get("cls") or {}
        cmp_["n"] += 1
        cmp_["same_set"] += int(set(on) == set(pr))
        cmp_["score_diff"] += [abs(on[c] - pr[c][0]["score"]) for c in set(on) & set(pr)]
hold = frame(last, T_END, model, done=True)[0].tobytes()
for _ in range(int(HOLD_S * FPS)):
    ff.stdin.write(hold)
ff.stdin.close()
assert ff.wait() == 0
sd = np.array(cmp_["score_diff"])
src = dict(note=C["note"] + "；Isaac Sim 依狀態紀錄逐格擺位算圖（跟車視角與手腕相機），非物理重跑；遮罩為同一分割模型對重播畫面之推論",
           run_dir=str(RUN.relative_to(ROOT)), takeover_t=t0, mission_s=T_END,
           layout="上：跟車視角 1280×720；下左：手腕相機 640×480；下右：遮罩辨識 640×480",
           frames=dict(every_physics_steps=16, n_rendered=len(mf["frames"]), n_used=len(sub), step=STEP,
                       follow_dir_meta_run=mf["run"], camera_dir_meta_run=mc["run"]),
           render=["資格考簡報/逐頁內容/第33頁/重播_相機視角.py（evaluation/isaac_m8_house_d2_replay.py 複本＋手腕／機身相機）",
                   "資格考簡報/逐頁內容/第33頁/算圖_相機視角.sh／算圖_相機視角_受限空間.sh",
                   "跟車視角：資格考簡報/逐頁內容/第33頁/算圖_代表案例.sh（evaluation/isaac_m8_house_d2_replay.py 未修改）"],
           camera=dict(mount="link_eef→camera_color_optical_frame（URDF）", res=[640, 480], hfov_deg=69.0, same_as="evaluation/isaac_m8_house_d2.py CAM"),
           seg=dict(weights="evaluation/house_seg_ckpt/run3/best.pth", score_t=HS.SCORE_T, bin_t=HS.BIN_T,
                    sha256=hashlib.sha256((ROOT / "evaluation/house_seg_ckpt/run3/best.pth").read_bytes()).hexdigest(),
                    classes_seen_frames=cmp_["seen"]),
           online_vs_replay=dict(rule="每個影片格找 0.10 s 內的實驗當時手腕相機線上辨識紀錄（frames_meta.json），比對偵測到的類別集合與同類最高分數",
                                 n_pairs=cmp_["n"], same_class_set=cmp_["same_set"],
                                 same_class_set_ratio=round(cmp_["same_set"] / max(cmp_["n"], 1), 4),
                                 score_abs_diff_median=float(np.median(sd)) if len(sd) else None,
                                 score_abs_diff_p95=float(np.percentile(sd, 95)) if len(sd) else None),
           phases=dict(source=str(C["ph"].relative_to(ROOT)), intervals_s=src_ph["phases_s"], rule=src_ph["phase_rule"]),
           speed=SPEED, fps=FPS, hold_s=HOLD_S, poster_tau=round(pf["t"] - t0, 2),
           sha256={"log.npz": hashlib.sha256((RUN / "log.npz").read_bytes()).hexdigest(),
                   "frames_meta.json": hashlib.sha256((RUN / "frames_meta.json").read_bytes()).hexdigest()})
(HERE / f"{C['out']}_來源.json").write_text(json.dumps(src, ensure_ascii=False, indent=2))
print(out_mp4, out_mp4.stat().st_size, "bytes;", src["online_vs_replay"])
