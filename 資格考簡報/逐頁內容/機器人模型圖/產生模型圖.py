#!/usr/bin/env python3
"""移動機械臂模型圖（簡報紫色調）：左為 URDF 網格渲染＋座標系與元件標註，右為俯視 SE(2) 模型。"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch, Arc
from matplotlib.transforms import Affine2D
from PIL import Image

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"

INK, LINE, ACC = "#1f1530", "#4b2470", "#840684"      # 文字、座標線、強調（簡報主色）
LAV, WHEEL, SOFT = "#ede7f6", "#3a2f45", "#6b5b7b"

meta = json.loads((HERE / "模型渲染_紫色.json").read_text())
F = meta["frames"]
img = Image.open(HERE / "模型渲染_紫色.png")

fig = plt.figure(figsize=(12.8, 6.3), dpi=300)
axL = fig.add_axes([0.0, 0.10, 0.54, 0.86])
axR = fig.add_axes([0.555, 0.10, 0.44, 0.86])

# ---------------------------------------------------------------- 左：立體模型與座標系
axL.imshow(img, extent=[0, 2200, 2200, 0], zorder=1)
axL.set_xlim(-760, 2460); axL.set_ylim(2230, -40); axL.set_aspect("equal"); axL.axis("off")


def triad(key, scale=1.0):
    o = np.array(F[key]["o"])
    for ax_, ls in (("x", "-"), ("y", (0, (4, 2))), ("z", (0, (1, 1.6)))):
        e = o + (np.array(F[key][ax_]) - o) * scale
        axL.add_patch(FancyArrowPatch(o, e, arrowstyle="-|>", mutation_scale=9, lw=1.5, ls=ls,
                                      color=LINE, zorder=5, shrinkA=0, shrinkB=0))
    axL.plot(*o, "o", ms=4.2, color=LINE, zorder=6)


for k in ("B", "L", "A", "E", "C", "Cb"):
    triad(k)


def label(text, anchor, pos, ha="left", size=12.5):
    axL.annotate(text, xy=anchor, xytext=pos, ha=ha, va="center", fontsize=size, color=INK, zorder=7,
                 arrowprops=dict(arrowstyle="-", lw=0.9, color=SOFT, shrinkA=2, shrinkB=3))


label(r"底盤平面基準 $\{B\}$", F["B"]["o"], (-700, 1990))
label(r"四輪全向底盤" "\n" r"（十字配置）", (640, 2010), (-700, 2140), size=12)
label(r"2D LiDAR $\{L\}$" "\n" r"離地 0.2652 m", F["L"]["o"], (-700, 1500))
label(r"手臂基座 $\{A\}$" "\n" r"$^{B}p_A=(0.11,\,0,\,0.33)$ m", F["A"]["o"], (-700, 1290))
label(r"車尾收納盒" "\n" r"（放置夾取物）", (330, 1010), (-700, 830))
label(r"UFACTORY Lite 6" "\n" r"六軸手臂 $q_a\in\mathbb{R}^6$", (1180, 420), (-700, 420))
label(r"機身 RGB-D" "\n" r"相機 $\{C_b\}$", F["Cb"]["o"], (1830, 1420))
label(r"手腕 RGB-D" "\n" r"相機 $\{C\}$", F["C"]["o"], (1990, 470))
label(r"夾爪" "\n" r"TCP $\{E\}$", F["E"]["o"], (2030, 1120))

# 關節 q1–q6（q1/q2、q4/q5 原點重合，標在軸線上）
jpos = {"q_1": (np.array(F["A"]["o"]) + np.array(F["q1"]["o"])) / 2,
        "q_2": np.array(F["q2"]["o"]), "q_3": np.array(F["q3"]["o"]),
        "q_4,\\,q_5": np.array(F["q4"]["o"]), "q_6": np.array(F["q6"]["o"])}
offs = {"q_1": (-150, 0), "q_2": (-150, -30), "q_3": (-150, -10), "q_4,\\,q_5": (-165, 5), "q_6": (0, 125)}
for k, p in jpos.items():
    axL.plot(*p, "o", ms=6.5, mfc="white", mec=ACC, mew=1.6, zorder=6)
    dx, dy = offs[k]
    axL.text(p[0] + dx, p[1] + dy, f"${k}$", ha="center", va="center", fontsize=13, color=ACC, zorder=7)

# ---------------------------------------------------------------- 右：俯視 SE(2) 模型
axR.set_aspect("equal"); axR.axis("off")
axR.set_xlim(-0.25, 1.95); axR.set_ylim(-0.30, 1.78)
fig.text(0.27, 0.975, "立體：座標系與元件", ha="center", va="top", fontsize=14, color=INK)
fig.text(0.775, 0.975, "俯視：四輪十字配置與 SE(2) 位姿", ha="center", va="top", fontsize=14, color=INK)

# 世界座標
W0 = np.array([0.0, 0.0])
for d, lab, ls in (((0.42, 0), r"$x_W$", "-"), ((0, 0.42), r"$y_W$", (0, (4, 2)))):
    axR.add_patch(FancyArrowPatch(W0, W0 + d, arrowstyle="-|>", mutation_scale=11, lw=1.6, ls=ls, color=LINE))
    axR.text(*(W0 + np.array(d) * 1.12), lab, fontsize=13, color=INK, ha="center", va="center")
axR.text(-0.06, -0.08, r"$\{W\}$", fontsize=13, color=INK, ha="center", va="center")

pB = np.array([1.15, 0.64]); th = np.deg2rad(28)
R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
body = lambda v: pB + R @ np.asarray(v)
tr = Affine2D().rotate(th).translate(*pB) + axR.transData

# p_B 與 θ_B
axR.plot([0, pB[0]], [0, pB[1]], ls=(0, (3, 2)), lw=1.0, color=SOFT, zorder=1)
axR.text(0.50, 0.37, r"$p_B=(x_B,\,y_B)$", fontsize=13, color=INK, rotation=np.rad2deg(np.arctan2(pB[1], pB[0])),
         ha="center", va="center")

# 底盤外框與四輪
axR.add_patch(Circle(pB, 0.30, fc=LAV, ec=LINE, lw=1.6, zorder=2))
for ang in (0, 90, 180, 270):
    a = np.deg2rad(ang)
    c = np.array([0.245 * np.cos(a), 0.245 * np.sin(a)])
    rect = Rectangle((-0.019, -0.05), 0.038, 0.10, fc=WHEEL, ec="none", zorder=3,
                     transform=Affine2D().rotate(a).translate(*c) + tr)
    axR.add_patch(rect)

# 車尾收納盒（rear_bin_v1.yaml：中心 x −0.16 m，0.18 × 0.26 m；畫在輪之下、半透明，輪的十字配置仍可見）
axR.add_patch(Rectangle((-0.25, -0.13), 0.18, 0.26, fc="#c9b3e0", ec=LINE, lw=1.3, alpha=0.75, zorder=2.5, transform=tr))
axR.annotate("車尾收納盒", xy=body((-0.20, -0.10)), xytext=body((-0.36, -0.40)), fontsize=12, color=INK, ha="center",
             va="center", zorder=6, arrowprops=dict(arrowstyle="-", lw=0.9, color=SOFT, shrinkA=2, shrinkB=2))

# 機身相機與手臂基座
axR.add_patch(Rectangle((0.249, -0.012), 0.025, 0.09, fc="white", ec=WHEEL, lw=1.3, zorder=4,
                        transform=Affine2D().translate(0, -0.045 + 0.033) + tr))
axR.plot(*body((0.11, 0)), "s", ms=6.5, mfc="white", mec=ACC, mew=1.6, zorder=6)
axR.text(*body((0.10, 0.085)), r"$\{A\}$", fontsize=12.5, color=INK, ha="center", va="center", zorder=6)
axR.annotate(r"$\{C_b\}$", xy=body((0.262, 0.033)), xytext=body((0.31, 0.29)), fontsize=12.5, color=INK,
             ha="center", va="center", zorder=6, arrowprops=dict(arrowstyle="-", lw=0.9, color=SOFT, shrinkA=2, shrinkB=2))

# 本體座標軸
for d, lab, ls in (((0.50, 0), r"$x_B$", "-"), ((0, 0.46), r"$y_B$", (0, (4, 2)))):
    axR.add_patch(FancyArrowPatch(pB, body(d), arrowstyle="-|>", mutation_scale=11, lw=1.6, ls=ls, color=LINE, zorder=5))
    axR.text(*body(np.array(d) * 1.13), lab, fontsize=13, color=INK, ha="center", va="center")
axR.plot(*pB, "o", ms=4.5, color=LINE, zorder=6)
axR.text(pB[0] + 0.178, pB[1] - 0.082, r"$\{B\},\{L\}$", fontsize=11.5, color=INK, ha="center", va="center", zorder=6)   # θ 參考虛線下方、L 線右側

# θ_B
axR.plot([pB[0], pB[0] + 0.46], [pB[1], pB[1]], ls=(0, (1, 1.6)), lw=1.1, color=SOFT, zorder=4)
axR.add_patch(Arc(pB, 0.66, 0.66, theta1=0, theta2=np.rad2deg(th), color=ACC, lw=1.5, zorder=4))
axR.text(pB[0] + 0.42 * np.cos(th / 2), pB[1] + 0.42 * np.sin(th / 2), r"$\theta_B$", fontsize=13, color=ACC, ha="center", va="center")

# 本體速度（放在底盤外側）
vx0, vx1 = body((0.42, 0.11)), body((0.70, 0.11))
axR.add_patch(FancyArrowPatch(vx0, vx1, arrowstyle="-|>", mutation_scale=14, lw=2.4, color=ACC, zorder=5))
axR.text(*body((0.62, 0.22)), r"$v_x^B$", fontsize=14, color=ACC, ha="center", va="center")
vy0, vy1 = body((-0.10, 0.34)), body((-0.10, 0.60))
axR.add_patch(FancyArrowPatch(vy0, vy1, arrowstyle="-|>", mutation_scale=14, lw=2.4, color=ACC, zorder=5))
axR.text(*body((-0.21, 0.52)), r"$v_y^B$", fontsize=14, color=ACC, ha="center", va="center")
a0, a1 = np.deg2rad(140), np.deg2rad(190)
w0 = body((0.37 * np.cos(a0), 0.37 * np.sin(a0))); w1 = body((0.37 * np.cos(a1), 0.37 * np.sin(a1)))
axR.add_patch(FancyArrowPatch(w0, w1, connectionstyle="arc3,rad=0.25", arrowstyle="-|>", mutation_scale=14,
                              lw=2.4, color=ACC, zorder=5))
axR.text(*body((0.49 * np.cos(np.deg2rad(165)), 0.49 * np.sin(np.deg2rad(165)))), r"$\omega_B$",
         fontsize=14, color=ACC, ha="center", va="center")

# 輪距 L 與十字配置直角
w_r = body((0, -0.245))
axR.plot([pB[0], w_r[0]], [pB[1], w_r[1]], lw=1.1, color=INK, zorder=4)
axR.text(*body((0.0, -0.42)), r"$L=0.245$ m", fontsize=12, color=INK, ha="center", va="center", zorder=6)
sq = 0.045                                            # 直角符號：−y_B 輪線與 +x_B 輪線夾 90°（十字配置）
axR.plot(*np.array([body((sq, 0)), body((sq, -sq)), body((0, -sq))]).T, lw=1.0, color=INK, zorder=4)

# 說明
notes = [r"本體速度 $\xi_B=[\,v_x^B,\ v_y^B,\ \omega_B\,]^{\top}$",
         r"底盤位姿 $X_B\in\mathrm{SE}(2)$：$(x_B,\,y_B,\,\theta_B)$"]
for i, t in enumerate(notes):
    axR.text(-0.22, 1.60 - i * 0.12, t, fontsize=12.5, color=INK, ha="left", va="center")

# ---------------------------------------------------------------- 下方：座標轉換鏈與線型說明
axB = fig.add_axes([0.0, 0.0, 1.0, 0.10]); axB.axis("off"); axB.set_xlim(0, 12.8); axB.set_ylim(0, 0.63)
chain = [(r"$\{W\}$", 1.55), (r"$\{B\}$", 3.45), (r"$\{A\}$", 5.35), (r"$\{E\}$", 7.45)]
for t, x in chain:
    axB.text(x, 0.30, t, fontsize=14, color=INK, ha="center", va="center")
for (t0, x0), (t1, x1), lab in zip(chain[:-1], chain[1:], [r"$^{W}T_B$", r"$^{B}T_A$", r"$^{A}T_E(q_a)$"]):
    axB.add_patch(FancyArrowPatch((x0 + 0.32, 0.30), (x1 - 0.32, 0.30), arrowstyle="-|>", mutation_scale=12,
                                  lw=1.5, color=LINE))
    axB.text((x0 + x1) / 2, 0.47, lab, fontsize=13.5, color=ACC, ha="center", va="center")
axB.text(0.25, 0.30, "座標轉換", fontsize=13, color=INK, ha="left", va="center")
axB.text(9.0, 0.30, r"座標軸線型　$x$：實線　$y$：虛線　$z$：點線", fontsize=12.5, color=INK, ha="left", va="center")

out = HERE / "機器人模型圖_紫色.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
