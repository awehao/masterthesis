#!/usr/bin/env python3
"""第 33 頁右欄：受限空間代表案例之全身運動（畫法同論文圖 4.8，資料換成受限空間第 1 組物件位置之移動中操作紀錄）。

12/07 晚 Howard「33代表案例我想放受限空間的」。紀錄＝evaluation/runs/m8house_d2_unified_241
（論文圖 4.5「受限空間中移動中操作之完整任務過程示例」同一筆；完整任務 325.1 s；無行人）。
(a) 底盤軌跡疊合受限空間平面圖（格局一＋六個新增方盒，方盒配色同論文圖 4.4），粗線為操作階段；
(b) 位姿差分後 1 s 置中移動平均之平移速度；(c) 量測關節角經正運動學求得之手臂末端至手臂基座水平距離。
階段、平滑、伸出距離與字型皆照 預口試論文/第四章_最新實驗重整版/build_scene_figures.py（論文圖 4.8）；
該程式匯入時會重畫論文圖檔，故不直接匯入，只複製其畫法。
輸出：右_受限空間代表案例全身運動.png、右_受限空間代表案例全身運動_來源.json。
執行：env -u VIRTUAL_ENV nice -n 15 /usr/bin/python3 產生受限空間代表案例圖.py
"""
import hashlib
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/claude-1000/s/661634897369/scratchpad/mpl")
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "第八次進度報告素材/產生程式"))
import build_m8_e0_layout_maps as layouts                              # noqa: E402
from matplotlib import font_manager                                   # noqa: E402
from matplotlib.lines import Line2D                                   # noqa: E402
from matplotlib.patches import FancyArrowPatch, Patch, Polygon        # noqa: E402
from matplotlib.text import Text                                      # noqa: E402

RUN = ROOT / "evaluation/runs/m8house_d2_unified_241"
SCENE = ROOT / "evaluation/experiments/20261128_m8_house_r2w3c_scene.json"
URDF = ROOT / "evaluation/models/omni_bot_manip.urdf"
KAIU = ROOT / "預口試論文/overleaf/fonts/kaiu.ttf"
RENAME = [("起始房", "臥室"), ("取物區", "右側房間")]
ORANGE, ORANGE_EDGE = "#E3A06B", "#AD5C27"                               # 論文圖 4.4 新增方盒
OUT_PNG = HERE / "右_受限空間代表案例全身運動.png"

# ---------------------------------------------------------------- 場景
scene = json.loads(SCENE.read_text())
obst_path = ROOT / scene["obstacles"]["path"]
door_path = ROOT / scene["door"]["asset"]
drawer_path = ROOT / scene["drawer"]["asset"]
for p, key in [(obst_path, "obstacles"), (door_path, "door"), (drawer_path, "drawer")]:
    assert hashlib.sha256(p.read_bytes()).hexdigest() == scene[key]["sha256"], p
obst = json.loads(obst_path.read_text())
door = yaml.safe_load(door_path.read_text())
drawer = yaml.safe_load(drawer_path.read_text())
added = [o for o in obst["static_unknown"] if o["name"].startswith("unknown_c")]
base5 = dict(obst, static_unknown=[o for o in obst["static_unknown"] if not o["name"].startswith("unknown_c")])
assert len(added) == 6 and len(base5["static_unknown"]) == 5

# ---------------------------------------------------------------- 紀錄
res = json.loads((RUN / "result.json").read_text())
assert res["walkers"] is None and all(b["in_bin"] for b in res["bin"]["end"])
EV = json.loads((RUN / "d2_d2w.json").read_text())["events"]


def first(what, after=0.0, **match):
    for e in EV:
        if e["what"] == what and e["t"] >= after and all(e.get(k) == v for k, v in match.items()):
            return e["t"]
    raise KeyError((what, after, match))


start = first("d2_takeover")
PHASES = [
    ("開門", first("app_start"), first("pass_phase", phase="DRIVE"), "#c07a1c"),
    ("取放圓柱", first("pick_start"), first("pick_stowed"), "#7a5aa6"),
    ("抽屜取筆", first("pick_dr_start"), first("pick_stowed", first("pick_binned", first("pick_dr_start"))), "#b03a2e"),
    ("關抽屜", first("pick_close_unfold_anchor"), first("pick_stowed", first("pick_dr_closed")), "#d0679a"),
    ("回程關門", first("pick_door_close_start"), first("pick_stowed", first("pick_door_closed")), "#8a5a10"),
]
PHASES = [(n, a - start, b - start, c) for n, a, b, c in PHASES]
assert all(PHASES[i][2] <= PHASES[i + 1][1] for i in range(4)), PHASES

z = np.load(RUN / "log.npz")
cols = {str(v): i for i, v in enumerate(z["cols"])}
L = z["L"][::10]                                                        # 0.1 s 取樣（同論文圖 4.8 的資料快照）
T_END = 325.1
t = L[:, cols["t"]] - start
use = (t >= 0) & (t <= T_END + 1e-6)
t = t[use]
xy = L[use][:, [cols["q0"], cols["q1"]]]
q = L[use][:, [cols[f"q{i}"] for i in range(3, 9)]]
assert abs(t[-1] - T_END) < .15, t[-1]


def arm_chain(urdf):
    joints = {j.find("child").get("link"): j for j in ET.parse(urdf).getroot().findall("joint")}
    chain, link = [], "link_tcp"
    while link != "link_base":
        j = joints[link]; chain.insert(0, j); link = j.find("parent").get("link")
    return chain


def rpy(rr, pp, yy):
    cr, sr, cp, sp, cy, sy = np.cos(rr), np.sin(rr), np.cos(pp), np.sin(pp), np.cos(yy), np.sin(yy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tcp_in_arm_base(chain, qa):
    T, k = np.eye(4), 0
    for j in chain:
        o = j.find("origin"); A = np.eye(4)
        A[:3, :3] = rpy(*np.array(o.get("rpy").split(), float)); A[:3, 3] = np.array(o.get("xyz").split(), float)
        T = T @ A
        if j.get("type") == "revolute":
            x, y, zz = np.array(j.find("axis").get("xyz").split(), float)
            c, s = np.cos(qa[k]), np.sin(qa[k]); k += 1
            R = np.array([[c + x * x * (1 - c), x * y * (1 - c) - zz * s, x * zz * (1 - c) + y * s],
                          [y * x * (1 - c) + zz * s, c + y * y * (1 - c), y * zz * (1 - c) - x * s],
                          [zz * x * (1 - c) - y * s, zz * y * (1 - c) + x * s, c + zz * zz * (1 - c)]])
            B = np.eye(4); B[:3, :3] = R; T = T @ B
    assert k == 6
    return T[:3, 3]


assert any(line.split()[0] == hashlib.sha256(URDF.read_bytes()).hexdigest()
           for line in (RUN / "versions.sha256").read_text().splitlines() if line.strip()), "模型須與該次紀錄一致"
chain = arm_chain(URDF)
P = np.array([tcp_in_arm_base(chain, qa) for qa in q])
reach = np.hypot(P[:, 0], P[:, 1])
dt = float(np.median(np.diff(t))); SMOOTH_S = 1.0
win = int(round(SMOOTH_S / dt)) | 1
raw = np.linalg.norm(np.gradient(xy, t, axis=0), axis=1)
speed = np.convolve(np.pad(raw, win // 2, mode="edge"), np.ones(win) / win, mode="valid")
assert speed.shape == t.shape

# ---------------------------------------------------------------- 繪圖（同論文圖 4.8）
TRACK = "#3a4652"
plt = layouts.M.setup_rendering()
font_manager.fontManager.addfont(str(KAIU))
KAIU_NAME = font_manager.FontProperties(fname=str(KAIU)).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
fig = plt.figure(figsize=(7.4, 7.6))
gs = fig.add_gridspec(3, 1, height_ratios=[2.45, 1, 1], hspace=.25, left=.105, right=.985, top=.915, bottom=.07)
axm = fig.add_subplot(gs[0])
layouts.draw_map(axm, scene, base5, door, drawer, "A", 9.0)
for pt in list(axm.patches):                                           # 本實驗無行人：移除行人往返路段
    if isinstance(pt, FancyArrowPatch) and pt.get_linestyle() not in ("-", "solid"):
        pt.remove()
for o in added:
    axm.add_patch(Polygon(layouts.polygon_xy([o["x"], o["y"]], o["size"], o["yaw_deg"]), closed=True,
                          facecolor=ORANGE, edgecolor=ORANGE_EDGE, linewidth=1.0, zorder=4))
axm.set_title("")
d = layouts.display_xy(xy)
axm.plot(d[:, 0], d[:, 1], color=TRACK, lw=1.0, zorder=8, solid_capstyle="round")
for name, a, b, col in PHASES:
    m = (t >= a) & (t <= b)
    axm.plot(d[m, 0], d[m, 1], color=col, lw=3.0, zorder=9, solid_capstyle="round", alpha=.9)
axm.text(.0, .985, "(a) 底盤軌跡（受限空間）", transform=axm.transAxes, ha="left", va="bottom", fontsize=11.5)
fig.legend(handles=[Patch(facecolor=c, alpha=.85, label=n) for n, _, _, c in PHASES], loc="upper center",
           bbox_to_anchor=(.54, 1.0), ncol=5, frameon=False, fontsize=10.5, handlelength=1.4, columnspacing=1.4)
fig.legend(handles=[Line2D([], [], color=TRACK, lw=1.2, label="底盤軌跡"),
                    Patch(facecolor=ORANGE, edgecolor=ORANGE_EDGE, label="新增方盒"),
                    Line2D([], [], color=".45", lw=.9, ls=":", label="參考速度 0.26 m/s")], loc="upper center",
           bbox_to_anchor=(.54, .968), ncol=3, frameon=False, fontsize=10.5, handlelength=1.6, columnspacing=2.0)

av = fig.add_subplot(gs[1])
ar = fig.add_subplot(gs[2], sharex=av)
av.plot(t, speed, color=TRACK, lw=1.0)
av.axhline(.26, color=".45", lw=.8, ls=":")
av.set(ylabel="速度（m/s）", ylim=(0, .43))
ar.plot(t, reach, color=TRACK, lw=1.0)
ar.set(xlabel="任務時間（s）", ylabel="伸出距離（m）", ylim=(0, .65), xlim=(0, t[-1]))
for ax, tag in ((av, "(b) 平移速度"), (ar, "(c) 手臂末端水平伸出距離")):
    for name, a, b, col in PHASES:
        ax.axvspan(a, b, color=col, alpha=.20, lw=0, zorder=0)
    ax.grid(axis="y", color=".88", lw=.7); ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.text(0, 1.03, tag, transform=ax.transAxes, ha="left", va="bottom", fontsize=11.5)
for name, a, b, col in PHASES:
    av.text((a + b) / 2, .41, name, ha="center", va="top", fontsize=9.5, color="#263545")
plt.setp(av.get_xticklabels(), visible=False)
fig.canvas.draw()
for artist in fig.findobj(Text):                                         # 論文字型與室名（同 build_scene_figures.thesis_style）
    s = artist.get_text()
    if not s:
        continue
    for old, new in RENAME:
        s = s.replace(old, new)
    artist.set_text(s)
    artist.set_fontfamily([KAIU_NAME, "DejaVu Sans"])
fig.canvas.draw()
rend = fig.canvas.get_renderer()
ph_labels = [x for x in av.texts if x.get_text() in [p[0] for p in PHASES]]
for i in range(len(ph_labels) - 1):
    assert not ph_labels[i].get_window_extent(rend).overlaps(ph_labels[i + 1].get_window_extent(rend)), i
fig.savefig(OUT_PNG, dpi=260, bbox_inches="tight", pad_inches=.08, facecolor="white")
plt.close(fig)
(HERE / "右_受限空間代表案例全身運動_來源.json").write_text(json.dumps(dict(
    run_dir=str(RUN.relative_to(ROOT)), scene=str(SCENE.relative_to(ROOT)), mission_s=T_END,
    phases_s={n: [round(a, 2), round(b, 2)] for n, a, b, _ in PHASES},
    phase_rule="自該操作開始接近或展開手臂之事件，至手臂收妥之事件（同論文圖 4.8）",
    speed=f"位姿差分（{dt:.1f} s 取樣）後以 {SMOOTH_S:.0f} s 置中移動平均平滑",
    reach="量測關節角經 link_base→link_tcp 正運動學求末端位置，取其於手臂基座水平面之距離",
    method_source="預口試論文/第四章_最新實驗重整版/build_scene_figures.py（論文圖 4.8）",
    urdf_sha256=hashlib.sha256(URDF.read_bytes()).hexdigest()), ensure_ascii=False, indent=1) + "\n")
print(OUT_PNG)
