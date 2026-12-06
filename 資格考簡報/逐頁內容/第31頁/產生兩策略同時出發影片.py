#!/usr/bin/env python3
"""第 31 頁：受限空間中兩種操作策略同時出發之俯視重播（2D）。

12/06 晚 Howard：「可以放 2d 影片同時兩台開始跑得比較嘛 我想要結果也放這一頁」。
資料：論文表 4.7／4.8 所用的受限空間配對中，取物件位置第 6 組
（移動中操作 328.9 s、停車操作 381.4 s，相差 52.5 s＝受限空間成對平均差）：
  移動中操作 evaluation/runs/m8house_d2_unified_263、停車操作 evaluation/runs/m8house_d2_unified_260。
軌跡＝log.npz 的物理紀錄（底盤 x、y、偏航與六關節，每 0.01 s）；手臂末端以正運動學投影到平面。
時間軸＝任務時間（全身控制接手 takeover 起算，與論文完整任務時間相同定義）；
階段分界＝seed_batch_analyze 的事件（論文分段：開門、圓柱取放收納、開抽屜取筆收納、關抽屜、回程開關門，最後返回起點）。
場景＝r2w3c 受限空間登錄檔（牆、家具、抽屜櫃、既有未知障礙、六個新增方盒）；門扇依各趟紀錄門角繪製（兩台各一扇，同一鉸鏈）。
抽屜開度與圓柱、筆的位置未畫。播放 20 倍速。
輸出：左_兩策略同時出發_俯視重播.mp4、左_兩策略同時出發_封面.png（投影片預覽用的影格）、影片來源.json。
執行：env -u VIRTUAL_ENV nice -n 15 /usr/bin/python3 產生兩策略同時出發影片.py
"""
import hashlib
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/claude-1000/s/661634897369/scratchpad/mpl")
import numpy as np
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Polygon, Rectangle

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
EV = ROOT / "evaluation"
sys.path.insert(0, str(EV))
sys.path.insert(0, str(ROOT / "第八次進度報告素材/產生程式"))
import bottle_reach_scan as RS                                         # noqa: E402
import seed_batch_analyze as SA                                        # noqa: E402

RUNS = dict(M=263, S=260)
NAME = dict(M="移動中操作", S="停車操作")
COL = dict(M="#2B6CB0", S="#C2660A")
TINT = dict(M=("#2B6CB0", "#9DBDE3"), S=("#C2660A", "#F2BE8C"))
PHASES = [("takeover", "pass_start", "開門"), ("pass_start", "cyl_binned", "圓柱"), ("cyl_binned", "pen_binned", "抽屜取筆"),
          ("pen_binned", "dr_closed", "關抽屜"), ("dr_closed", "door_closed", "回程開關門"), ("door_closed", "end", "返回")]
SPEED, FPS, HOLD_S = 20.0, 15, 3.0
POSTER_T = 120.0
INK, MUTED = "#1f252c", "#5f6670"
plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "axes.unicode_minus": False})

SCENE = EV / "experiments/20261128_m8_house_r2w3c_scene.json"
scene = json.loads(SCENE.read_text())
obst_path = ROOT / scene["obstacles"]["path"]
door_path = ROOT / scene["door"]["asset"]
drawer_path = ROOT / scene["drawer"]["asset"]
for p, key in [(obst_path, "obstacles"), (door_path, "door"), (drawer_path, "drawer")]:
    assert hashlib.sha256(p.read_bytes()).hexdigest() == scene[key]["sha256"], p
obstacles = json.loads(obst_path.read_text())
door = yaml.safe_load(door_path.read_text())
drawer = yaml.safe_load(drawer_path.read_text())


def disp(x, y):
    """世界 (x, y) → 俯視圖 (y, −x)（同論文圖 4.4）。"""
    return np.asarray(y, float), -np.asarray(x, float)


def poly(center, size, yaw_deg=0.0):
    half = np.asarray(size[:2], float) / 2
    loc = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half
    a = np.deg2rad(yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    w = loc @ R.T + np.asarray(center[:2], float)
    return np.stack(disp(w[:, 0], w[:, 1]), axis=-1)


# ---------------------------------------------------------------- 資料
K = RS.K
data = {}
for k, n in RUNS.items():
    a = SA.analyze(n)
    assert a["verdict"] == "OK", (n, a["verdict"])
    m = a["marks"]
    z = np.load(EV / f"runs/m8house_d2_unified_{n}/log.npz")
    cols = list(z["cols"])
    L = z["L"]
    t0, t_end = float(m["takeover"]), float(m["end"])
    tau = L[:, 0] - t0
    keep = (tau >= -1e-9) & (tau <= t_end - t0 + 1e-9)
    tau, Q = tau[keep], L[keep][:, 1:10]
    door_deg = L[keep][:, cols.index("door_deg")]
    phases = [(float(m[a_]) - t0, float(m[b_]) - t0, lab) for a_, b_, lab in PHASES]
    data[k] = dict(run=n, tau=tau, Q=Q, door=door_deg, T=t_end - t0, phases=phases, mission_s=a["mission_s"])
    assert abs(data[k]["T"] - a["mission_s"]) < 0.06, (data[k]["T"], a["mission_s"])
T_MAX = max(v["T"] for v in data.values())


def state(k, tq):
    v = data[k]
    tq = min(max(tq, 0.0), v["T"])
    i = int(np.clip(np.searchsorted(v["tau"], tq), 0, len(v["tau"]) - 1))
    q = v["Q"][i]
    tcp = K.fk(q, "link_tcp")[:3, 3]
    return q, tcp, float(v["door"][i]), i


# ---------------------------------------------------------------- 版面
W_IN, H_IN, DPI = 7.5, 5.4, 200
fig = plt.figure(figsize=(W_IN, H_IN), dpi=DPI)
fig.patch.set_facecolor("white")
ax = fig.add_axes([0.015, 0.262, 0.97, 0.655])
ax.set_xlim(-7.25, 12.65)
ax.set_ylim(-5.25, 5.25)
ax.set_aspect("equal")
ax.axis("off")

for it in scene["walls"]:
    ax.add_patch(Polygon(poly(it["c"], it["s"]), closed=True, fc="#535E68", ec="#535E68", lw=.5, zorder=1))
for it in scene["furniture"]:
    ax.add_patch(Polygon(poly(it["c"], it["s"]), closed=True, fc="#E5E8EB", ec="#8A939B", lw=.5, zorder=1))
lo, hi = door["wall"]["extent_x"]
gap, th_w = door["frame_clear_width"], door["wall"]["thickness"]
for a_, b_ in [(lo, -door["wall"].get("hinge_side_recess", 0)), (gap, hi)]:
    ax.add_patch(Polygon(poly([(a_ + b_) / 2, th_w / 2], [b_ - a_, th_w]), closed=True, fc="#535E68", ec="#535E68", lw=.5, zorder=1))
pose = scene["drawer"]["pose"]
ang = np.deg2rad(pose[2])
Rz = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
for _, c_, s_ in drawer["cabinet"]:
    xy = np.asarray(c_[:2]) @ Rz.T + np.asarray(pose[:2])
    ax.add_patch(Polygon(poly(xy, s_, pose[2]), closed=True, fc="#B9CAD3", ec="#236D91", lw=.6, zorder=2))
for it in obstacles["static_unknown"]:
    added = it["name"].startswith("unknown_c")
    ax.add_patch(Polygon(poly([it["x"], it["y"]], it["size"], it["yaw_deg"]), closed=True,
                         fc="#7A838C" if added else "#B4BAC0", ec="#3F4750" if added else "#7A838C",
                         lw=.9 if added else .5, hatch="////" if added else None, zorder=2))
for (x_, y_, s_) in [(-4.0, 3.55, "臥室"), (4.9, 3.55, "客廳"), (10.3, .65, "右側房間"), (4.2, -2.75, "茶几"), (10.3, 4.0, "抽屜櫃")]:
    ax.text(x_, y_, s_, ha="center", va="center", fontsize=8.5, color=MUTED, zorder=3)
sx, sy = disp(scene["start"]["pose"]["x"], scene["start"]["pose"]["y"])
ax.plot(sx, sy, marker="o", ms=5, mfc="white", mec=MUTED, mew=1.0, zorder=3)
ax.text(sx, sy - .62, "起終點", ha="center", va="center", fontsize=8, color=MUTED, zorder=3)

art = {}
for k in ("S", "M"):                                   # 後畫移動中操作，重疊時在上
    c = COL[k]
    trail, = ax.plot([], [], color=c, lw=1.0, alpha=.45, zorder=4)
    leaf, = ax.plot([], [], color=c, lw=2.6, solid_capstyle="butt", zorder=5)
    body = Circle((0, 0), .30, fc="white", ec=c, lw=1.6, zorder=7)
    ax.add_patch(body)
    head, = ax.plot([], [], color=c, lw=1.4, zorder=8)
    arm, = ax.plot([], [], color=c, lw=2.2, solid_capstyle="round", zorder=8)
    tcp, = ax.plot([], [], "o", ms=3.6, mfc=c, mec="white", mew=.6, zorder=9)
    art[k] = dict(trail=trail, leaf=leaf, body=body, head=head, arm=arm, tcp=tcp)

# 上方：圖例與時鐘
for i, k in enumerate(("M", "S")):
    x0 = .03 + i * .2
    fig.patches.append(Circle((x0, .955), .012, transform=fig.transFigure, fc="white", ec=COL[k], lw=1.6, figure=fig))
    fig.text(x0 + .022, .955, NAME[k], ha="left", va="center", fontsize=11, color=INK, fontweight="bold")
fig.patches.append(Rectangle((.44, .942), .026, .026, transform=fig.transFigure, fc="#7A838C", ec="#3F4750", hatch="////", lw=.7, figure=fig))
fig.text(.472, .955, "新增方盒", ha="left", va="center", fontsize=10, color=INK)
clock = fig.text(.975, .955, "", ha="right", va="center", fontsize=12, color=INK, fontweight="bold")
fig.text(.735, .955, f"{SPEED:.0f} 倍速播放", ha="right", va="center", fontsize=9, color=MUTED)

# 下方：兩條階段進度條
tl = fig.add_axes([0.135, 0.045, 0.835, 0.19])
tl.set_xlim(0, 400)
tl.set_ylim(-.55, 1.55)
for sp in ("top", "right", "left"):
    tl.spines[sp].set_visible(False)
tl.set_yticks([])
tl.set_xticks([0, 100, 200, 300, 400])
tl.set_xticklabels(["0", "100", "200", "300", "400 s"], fontsize=8, color=MUTED)
tl.tick_params(axis="x", length=2, color="#9aa0a6")
tl.spines["bottom"].set_color("#9aa0a6")
LANE = dict(M=1.0, S=0.0)
for k in ("M", "S"):
    tl.text(-6, LANE[k], NAME[k], ha="right", va="center", fontsize=10, color=COL[k], fontweight="bold")
    segs = []
    for j, (a_, b_, lab) in enumerate(data[k]["phases"]):
        dark = j % 2 == 0
        r = Rectangle((a_, LANE[k] - .31), 0, .62, fc=TINT[k][0 if dark else 1], ec="white", lw=.6, zorder=1)
        tl.add_patch(r)
        txt = tl.text((a_ + b_) / 2, LANE[k], lab, ha="center", va="center", fontsize=7.5 if (b_ - a_) < 30 else 8.5,
                      color="white" if dark else INK, zorder=2, visible=False)
        segs.append((a_, b_, r, txt))
    done = tl.text(data[k]["T"] + 4, LANE[k], f"{data[k]['T']:.1f} s", ha="left", va="center", fontsize=9.5,
                   color=COL[k], fontweight="bold", visible=False)
    art[k].update(segs=segs, done=done)
cursor = tl.axvline(0, color=INK, lw=.8, zorder=3)
gap_txt = tl.text(395, 1.52, "", ha="right", va="bottom", fontsize=9.5, color=INK, fontweight="bold")


def draw(tq):
    for k in ("M", "S"):
        q, tcp_w, ddeg, i = state(k, tq)
        a = art[k]
        bx, by = disp(q[0], q[1])
        P = data[k]["Q"][: i + 1: 20]
        a["trail"].set_data(*disp(P[:, 0], P[:, 1]))
        a["body"].center = (float(bx), float(by))
        hx, hy = np.sin(q[2]), -np.cos(q[2])                       # 世界偏航 → 俯視方向
        a["head"].set_data([bx, bx + .30 * hx], [by, by + .30 * hy])
        tx, ty = disp(tcp_w[0], tcp_w[1])
        a["arm"].set_data([bx, tx], [by, ty])
        a["tcp"].set_data([tx], [ty])
        th = np.deg2rad(ddeg)                                       # 門扇向臥室側（世界 −y）擺
        L_ = door["leaf"]["length"]
        a["leaf"].set_data([0, -L_ * np.sin(th)], [0, -L_ * np.cos(th)])
        for a_, b_, r, txt in a["segs"]:
            r.set_width(max(0.0, min(tq, b_) - a_))
            r.set_visible(tq > a_)
            txt.set_visible(tq >= b_)
        a["done"].set_visible(tq >= data[k]["T"])
    cursor.set_xdata([min(tq, T_MAX)] * 2)
    cursor.set_visible(tq < T_MAX)
    clock.set_text(f"任務時間 {min(tq, T_MAX):5.1f} s")
    if tq >= T_MAX:
        gap_txt.set_text(f"相差 {round(data['S']['T'], 1) - round(data['M']['T'], 1):.1f} s")   # 用顯示的兩個完成時間相減（同論文 52.5 s）
    else:
        gap_txt.set_text("")


# ---------------------------------------------------------------- 輸出
out_mp4 = HERE / "左_兩策略同時出發_俯視重播.mp4"
out_png = HERE / "左_兩策略同時出發_封面.png"
draw(POSTER_T)
fig.savefig(out_png, dpi=DPI)
if os.environ.get("POSTER_ONLY"):
    raise SystemExit(f"poster only: {out_png}")
times = list(np.arange(0.0, T_MAX, SPEED / FPS)) + [T_MAX] * int(HOLD_S * FPS)
writer = FFMpegWriter(fps=FPS, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-crf", "22", "-preset", "slow"])
with writer.saving(fig, str(out_mp4), dpi=DPI):
    for tq in times:
        draw(tq)
        writer.grab_frame()
src = dict(note="受限空間第 6 組物件位置配置之兩種策略完成紀錄；任務時間自全身控制接手起算",
           runs={NAME[k]: dict(run_dir=f"evaluation/runs/m8house_d2_unified_{v['run']}", mission_s=v["mission_s"],
                               phases=[[round(a_, 2), round(b_, 2), lab] for a_, b_, lab in v["phases"]]) for k, v in data.items()},
           scene=str(SCENE.relative_to(ROOT)), speed=SPEED, fps=FPS, frames=len(times), poster_t=POSTER_T,
           drawn=["牆", "家具", "抽屜櫃", "既有未知障礙", "新增方盒（6 個）", "門扇（各趟門角）", "底盤（半徑 0.30 m 圓）", "偏航", "手臂末端平面投影"],
           not_drawn=["抽屜開度", "圓柱與筆的位置", "手臂連桿形狀"])
(HERE / "影片來源.json").write_text(json.dumps(src, ensure_ascii=False, indent=2))
print(out_mp4, out_mp4.stat().st_size, "bytes,", len(times), "frames")
