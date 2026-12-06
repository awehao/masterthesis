#!/usr/bin/env python3
"""第 32 頁：兩種住宅格局（有行人）之移動中操作俯視重播（2D，左右並排）。

12/07 Howard：「影片」「我要ab格局的」。
資料：論文表 4.9／4.10 所用的住宅整合任務紀錄中，有行人、移動中操作、第 1 組圓柱位置：
  格局一 evaluation/runs/m8house_d2_unified_321（＝論文 4.5.3 節代表案例，343.8 s）
  格局二 evaluation/runs/m8house_d2_unified_377（341.0 s）。
軌跡＝log.npz 的物理紀錄（底盤 x、y、偏航與六關節，每 0.01 s）；手臂末端以正運動學投影到平面。
行人＝result.json 的行人位置紀錄（每 0.1 s，半徑 0.25 m 圓），虛線為各行人往返路段（障礙登錄檔）。
時間軸＝任務時間（全身控制接手 takeover 起算，與論文完整任務時間相同定義），兩格局同時起播。
階段＝seed_batch_analyze 的事件（同第 31 頁：開門、圓柱取放、抽屜取筆、關抽屜、回程開關門、返回起點）。
場景＝格局一 r2w3、格局二 e0b 登錄檔（牆、家具、抽屜櫃、未知障礙物）；門扇依各趟紀錄門角繪製。
抽屜開度與圓柱、筆的位置未畫。播放 20 倍速。
輸出：上_兩格局_俯視重播.mp4、上_兩格局_封面.png（投影片預覽用的影格）、影片來源.json。
執行：env -u VIRTUAL_ENV nice -n 15 /usr/bin/python3 產生兩格局影片.py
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
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, Rectangle

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
EV = ROOT / "evaluation"
sys.path.insert(0, str(EV))
sys.path.insert(0, str(ROOT / "第八次進度報告素材/產生程式"))
import bottle_reach_scan as RS                                         # noqa: E402
import seed_batch_analyze as SA                                        # noqa: E402

LAYOUTS = dict(
    A=dict(name="格局一", run=321, scene=EV / "experiments/20261121_m8_house_r2w3_scene.json",
           rooms=[(-4.0, 3.55, "臥室"), (4.9, 3.55, "客廳"), (10.3, .65, "右側房間")], drawer_lab=(-1.35, -.75)),
    B=dict(name="格局二", run=377, scene=EV / "experiments/20261129_m8_house_e0b_scene.json",
           rooms=[(-4.0, 3.55, "臥室"), (5.6, 3.3, "客廳"), (10.2, 2.4, "右側房間")], drawer_lab=(-1.40, .70)),
)
PHASES = [("takeover", "pass_start", "開門"), ("pass_start", "cyl_binned", "圓柱取放"), ("cyl_binned", "pen_binned", "抽屜取筆"),
          ("pen_binned", "dr_closed", "關抽屜"), ("dr_closed", "door_closed", "回程開關門"), ("door_closed", "end", "返回起點")]
SPEED, FPS, HOLD_S = 20.0, 15, 3.0
POSTER_T = 150.0
ROBOT = "#2B6CB0"
WALK, WALK_FILL = "#3F7F5F", "#A9CDB8"
INK, MUTED = "#1f252c", "#5f6670"
plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "axes.unicode_minus": False})


def disp(x, y):
    """世界 (x, y) → 俯視圖 (y, −x)（同論文圖 4.6）。"""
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
for k, L_ in LAYOUTS.items():
    sc = json.loads(L_["scene"].read_text())
    paths = dict(obstacles=ROOT / sc["obstacles"]["path"], drawer=ROOT / sc["drawer"]["asset"])
    for key, p in paths.items():
        assert hashlib.sha256(p.read_bytes()).hexdigest() == sc[key]["sha256"], p
    L_.update(sc=sc, obst=json.loads(paths["obstacles"].read_text()), drawer=yaml.safe_load(paths["drawer"].read_text()),
              door=yaml.safe_load((ROOT / sc["door"]["asset"]).read_text()))
    a = SA.analyze(L_["run"])
    assert a["verdict"] == "OK", (L_["run"], a["verdict"])
    m = a["marks"]
    rd = EV / f"runs/m8house_d2_unified_{L_['run']}"
    z = np.load(rd / "log.npz")
    cols = list(z["cols"])
    Lg = z["L"]
    t0, t_end = float(m["takeover"]), float(m["end"])
    tau = Lg[:, 0] - t0
    keep = (tau >= -1e-9) & (tau <= t_end - t0 + 1e-9)
    wk = json.loads((rd / "result.json").read_text())["walkers"]
    WL = np.asarray(wk["log"], float)
    L_.update(t0=t0, tau=tau[keep], Q=Lg[keep][:, 1:10], doordeg=Lg[keep][:, cols.index("door_deg")], T=t_end - t0,
              phases=[(float(m[a_]) - t0, float(m[b_]) - t0, lab) for a_, b_, lab in PHASES], mission_s=a["mission_s"],
              walk_t=WL[:, 0], walk_xy=WL[:, 1:].reshape(len(WL), -1, 2), walk_names=wk["names"])
    assert abs(L_["T"] - a["mission_s"]) < 0.06, (L_["T"], a["mission_s"])
    assert L_["walk_t"][0] <= t0 and L_["walk_t"][-1] >= t_end - .2, (L_["walk_t"][[0, -1]], t0, t_end)
T_MAX = max(v["T"] for v in LAYOUTS.values())


def state(L_, tq):
    tq = min(max(tq, 0.0), L_["T"])
    i = int(np.clip(np.searchsorted(L_["tau"], tq), 0, len(L_["tau"]) - 1))
    q = L_["Q"][i]
    tcp = K.fk(q, "link_tcp")[:3, 3]
    j = int(np.clip(np.searchsorted(L_["walk_t"], L_["t0"] + tq), 0, len(L_["walk_t"]) - 1))
    return q, tcp, float(L_["doordeg"][i]), i, L_["walk_xy"][j]


# ---------------------------------------------------------------- 版面
W_IN, H_IN, DPI = 9.3, 3.05, 200
fig = plt.figure(figsize=(W_IN, H_IN), dpi=DPI)
fig.patch.set_facecolor("white")
PANEL = dict(A=[0.008, 0.095, 0.487, 0.78], B=[0.505, 0.095, 0.487, 0.78])


def draw_scene(ax, L_):
    sc, door, drawer = L_["sc"], L_["door"], L_["drawer"]
    for it in sc["walls"]:
        ax.add_patch(Polygon(poly(it["c"], it["s"]), closed=True, fc="#535E68", ec="#535E68", lw=.5, zorder=1))
    for it in sc["furniture"]:
        hi_ = it.get("name") == "coffee_table"
        ax.add_patch(Polygon(poly(it["c"], it["s"]), closed=True, fc="#C9DCE6" if hi_ else "#E5E8EB",
                             ec="#236D91" if hi_ else "#8A939B", lw=.7 if hi_ else .5, zorder=1))
    lo, hi = door["wall"]["extent_x"]
    gap, th_w = door["frame_clear_width"], door["wall"]["thickness"]
    for a_, b_ in [(lo, -door["wall"].get("hinge_side_recess", 0)), (gap, hi)]:
        ax.add_patch(Polygon(poly([(a_ + b_) / 2, th_w / 2], [b_ - a_, th_w]), closed=True, fc="#535E68", ec="#535E68", lw=.5, zorder=1))
    pose = sc["drawer"]["pose"]
    ang = np.deg2rad(pose[2])
    Rz = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
    for _, c_, s_ in drawer["cabinet"]:
        xy = np.asarray(c_[:2]) @ Rz.T + np.asarray(pose[:2])
        ax.add_patch(Polygon(poly(xy, s_, pose[2]), closed=True, fc="#B9CAD3", ec="#236D91", lw=.6, zorder=2))
    for it in L_["obst"]["static_unknown"]:
        ax.add_patch(Polygon(poly([it["x"], it["y"]], it["size"], it["yaw_deg"]), closed=True,
                             fc="#A3AAB1", ec="#68717A", lw=.5, zorder=2))
    for w in L_["obst"]["walkers"]:
        (x0, y0), (x1, y1) = w["p0"], w["p1"]
        ax.plot(*disp([x0, x1], [y0, y1]), color=WALK, lw=.7, ls=(0, (3, 2.5)), alpha=.55, zorder=2)
    ct = next(it for it in sc["furniture"] if it.get("name") == "coffee_table")
    cx, cy = disp(*ct["c"][:2])
    dx, dy = disp(*pose[:2])
    ox, oy = L_["drawer_lab"]                                    # 抽屜櫃標字放在櫃子側邊，避開停在櫃前的機器人
    labels = L_["rooms"] + [(cx, cy - .62, "茶几"), (dx + ox, dy + oy, "抽屜櫃")]
    for (x_, y_, s_) in labels:
        ax.text(x_, y_, s_, ha="center", va="center", fontsize=7.5, color=MUTED, zorder=3)
    sx, sy = disp(sc["start"]["pose"]["x"], sc["start"]["pose"]["y"])
    ax.plot(sx, sy, marker="o", ms=4.5, mfc="white", mec=MUTED, mew=1.0, zorder=3)
    ax.text(sx, sy - .62, "起終點", ha="center", va="center", fontsize=7, color=MUTED, zorder=3)


art = {}
for k, L_ in LAYOUTS.items():
    ax = fig.add_axes(PANEL[k])
    ax.set_xlim(-7.25, 12.65)
    ax.set_ylim(-5.25, 5.25)
    ax.set_aspect("equal")
    ax.axis("off")
    draw_scene(ax, L_)
    walkers = []
    for _ in L_["walk_names"]:
        c = Circle((0, 0), .25, fc=WALK_FILL, ec=WALK, lw=.9, zorder=6)
        ax.add_patch(c)
        walkers.append(c)
    trail, = ax.plot([], [], color=ROBOT, lw=.9, alpha=.45, zorder=4)
    leaf, = ax.plot([], [], color="#8a5a10", lw=2.4, solid_capstyle="butt", zorder=5)
    body = Circle((0, 0), .30, fc="white", ec=ROBOT, lw=1.5, zorder=7)
    ax.add_patch(body)
    head, = ax.plot([], [], color=ROBOT, lw=1.3, zorder=8)
    arm, = ax.plot([], [], color=ROBOT, lw=2.0, solid_capstyle="round", zorder=8)
    tcp, = ax.plot([], [], "o", ms=3.2, mfc=ROBOT, mec="white", mew=.6, zorder=9)
    x0 = PANEL[k][0]
    fig.text(x0 + .012, .935, L_["name"], ha="left", va="center", fontsize=11, color=INK, fontweight="bold")
    status = fig.text(x0 + PANEL[k][2] - .012, .935, "", ha="right", va="center", fontsize=9.5, color=INK)
    art[k] = dict(walkers=walkers, trail=trail, leaf=leaf, body=body, head=head, arm=arm, tcp=tcp, status=status)

# 下方圖例
y_l = .048
fig.add_artist(Line2D([.040], [y_l], transform=fig.transFigure, marker="o", ms=7, mfc="white", mec=ROBOT, mew=1.4, ls=""))
fig.text(.056, y_l, "移動中操作：圓為底盤，線段為手臂末端平面投影", ha="left", va="center", fontsize=8, color=INK)
fig.add_artist(Line2D([.455], [y_l], transform=fig.transFigure, marker="o", ms=7, mfc=WALK_FILL, mec=WALK, mew=.9, ls=""))
fig.text(.471, y_l, "行人，虛線為往返路段", ha="left", va="center", fontsize=8, color=INK)
fig.patches.append(Rectangle((.648, y_l - .016), .016, .032, transform=fig.transFigure, fc="#A3AAB1", ec="#68717A", lw=.5, figure=fig))
fig.text(.670, y_l, "未知障礙物", ha="left", va="center", fontsize=8, color=INK)
fig.text(.988, y_l, f"{SPEED:.0f} 倍速播放", ha="right", va="center", fontsize=8, color=MUTED)


def draw(tq):
    for k, L_ in LAYOUTS.items():
        q, tcp_w, ddeg, i, wxy = state(L_, tq)
        a = art[k]
        bx, by = disp(q[0], q[1])
        P = L_["Q"][: i + 1: 20]
        a["trail"].set_data(*disp(P[:, 0], P[:, 1]))
        a["body"].center = (float(bx), float(by))
        hx, hy = np.sin(q[2]), -np.cos(q[2])                       # 世界偏航 → 俯視方向
        a["head"].set_data([bx, bx + .30 * hx], [by, by + .30 * hy])
        tx, ty = disp(tcp_w[0], tcp_w[1])
        a["arm"].set_data([bx, tx], [by, ty])
        a["tcp"].set_data([tx], [ty])
        th = np.deg2rad(ddeg)                                       # 門扇向臥室側（世界 −y）擺
        Ld = L_["door"]["leaf"]["length"]
        a["leaf"].set_data([0, -Ld * np.sin(th)], [0, -Ld * np.cos(th)])
        for c, (wx, wy) in zip(a["walkers"], wxy):
            c.center = tuple(float(v) for v in disp(wx, wy))
        if tq >= L_["T"]:
            a["status"].set_text(f"完成　任務時間 {L_['T']:.1f} s")
            a["status"].set_fontweight("bold")
        else:
            lab = next(lab for a_, b_, lab in L_["phases"] if tq < b_)
            a["status"].set_text(f"{lab}　任務時間 {tq:5.1f} s")
            a["status"].set_fontweight("normal")


# ---------------------------------------------------------------- 輸出
out_mp4 = HERE / "上_兩格局_俯視重播.mp4"
out_png = HERE / "上_兩格局_封面.png"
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
src = dict(note="住宅整合任務：有行人、移動中操作、第 1 組圓柱位置之兩格局完成紀錄；任務時間自全身控制接手起算，兩格局同時起播",
           runs={L_["name"]: dict(run_dir=f"evaluation/runs/m8house_d2_unified_{L_['run']}", scene=str(L_["scene"].relative_to(ROOT)),
                                  mission_s=L_["mission_s"],
                                  phases=[[round(a_, 2), round(b_, 2), lab] for a_, b_, lab in L_["phases"]]) for L_ in LAYOUTS.values()},
           speed=SPEED, fps=FPS, frames=len(times), poster_t=POSTER_T,
           drawn=["牆", "家具（茶几加框）", "抽屜櫃", "未知障礙物", "行人（紀錄位置，半徑 0.25 m）與往返路段", "門扇（各趟門角）",
                  "底盤（半徑 0.30 m 圓）", "偏航", "手臂末端平面投影"],
           not_drawn=["抽屜開度", "圓柱與筆的位置", "手臂連桿形狀"])
(HERE / "影片來源.json").write_text(json.dumps(src, ensure_ascii=False, indent=2))
print(out_mp4, out_mp4.stat().st_size, "bytes,", len(times), "frames")
