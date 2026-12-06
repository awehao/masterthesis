#!/usr/bin/env python3
"""論文 3.5.3 節：底盤選位之候選篩選與任務銜接俯視示意（取代原 base_selection_topview）。

12/06 晚 Howard：第 25 頁改用第八次進度報告第 6 頁的選位圖，「那個圖修一下，改掉原本論文圖」。
幾何沿用 第八次進度報告素材/產生程式/build_m8_selection_next_task.py（--include-infeasible 版），
依論文圖規格重繪：印刷寬 5.8 in、文字 ≥11 pt、中文標楷體、拉丁字與數學 STIX；
拿掉未說明的通過段出口方塊、圖例、成本式與註記（說明放圖說）；候選 B 與下一任務目標的標籤
移開，避免壓到茶几與畫面邊界。候選分類、位姿、構型與路徑為原理示意，未計算實際成本。
輸出 base_selection_next_task.png／.pdf（舊 base_selection_topview 由 build_base_selection_thesis.py 產生，保留未刪）。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch, PathPatch
from matplotlib.path import Path as MplPath

HERE = Path(__file__).resolve().parent
KAIU = HERE.parents[1] / "fonts/kaiu.ttf"
font_manager.fontManager.addfont(str(KAIU))
plt.rcParams.update({"font.family": ["STIXGeneral", font_manager.FontProperties(fname=str(KAIU)).get_name()],
                     "mathtext.fontset": "stix", "savefig.facecolor": "white",
                     "pdf.fonttype": 42, "ps.fonttype": 42})
INK, MUTED, C_COL, D_COL, REJ = "#1f252c", "#4a525c", "#214D70", "#6f7782", "#6f676c"
FS, FM = 11, 12.5                       # 中文標籤、數學符號字級（印刷尺寸）

X0, X1, Y0, Y1 = -0.10, 10.05, -0.30, 7.35
W = 5.8
H = W * (Y1 - Y0) / (X1 - X0)
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1])
ax.set(xlim=(X0, X1), ylim=(Y0, Y1), aspect="equal")
ax.axis("off")
texts = []


def label(x, y, s, size=FS, color=INK, **kw):
    o = dict(ha="center", va="center", zorder=12)
    o.update(kw)
    texts.append(ax.text(x, y, s, fontsize=size, color=color, linespacing=1.25, **o))


def leader(p, q, color=MUTED):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=color, lw=.7, zorder=9)


def arrow(p0, p1, color, width=1.0, scale=9, zorder=4):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=scale, lw=width,
                                 color=color, zorder=zorder, shrinkA=0, shrinkB=0))


def base(p, theta, color, current=False):
    x, y = p
    ax.add_patch(Circle((x, y), .32, fc="white", ec=color, lw=1.2,
                        ls="-" if current else (0, (4, 2.5)), zorder=5))
    arrow((x - .10 * np.cos(theta), y - .10 * np.sin(theta)),
          (x + .23 * np.cos(theta), y + .23 * np.sin(theta)), color, .9, 8, 6)


def dashed(points, color, curve=False):
    if curve:
        path = MplPath(points, [MplPath.MOVETO] + [MplPath.CURVE4] * 3)
        ax.add_patch(PathPatch(path, fill=False, ec=color, lw=1.2, ls=(0, (5, 3)), zorder=2))
    else:
        pts = np.asarray(points, float)
        ax.plot(pts[:, 0], pts[:, 1], color=color, lw=1.2, ls=(0, (5, 3)), zorder=2)


# 茶几與操作目標
ax.add_patch(Rectangle((4.10, 2.90), 2.75, 2.10, fc="#F1F2F4", ec="#9299A1", lw=.9, zorder=1))
label(5.48, 4.66, "茶几平面投影", color=MUTED)
target = (4.55, 3.85)
ax.add_patch(Circle(target, .13, fc="white", ec=INK, lw=1.0, zorder=10))
ax.plot(*target, marker="+", ms=7, mew=.9, color=INK, zorder=11)
label(5.86, 3.86, "視覺估測之\n操作目標")
leader((4.68, 3.85), (5.18, 3.86))

current, c, d = (.90, .70), (2.95, 3.85), (4.55, 1.65)
c_in, c_out = (2.95, 3.10), (2.95, 4.65)
d_in, d_out = (3.80, 1.65), (5.35, 1.65)
goal = (8.65, 5.95)

# 進入路程
dashed([(.90, 1.02), (1.45, 1.48), (2.45, 2.30), c_in], C_COL, curve=True)
dashed([(1.22, .70), (2.20, .70), (3.10, 1.38), d_in], D_COL, curve=True)
arrow((2.57, 2.57), (2.73, 2.80), C_COL)
arrow((3.17, 1.27), (3.40, 1.42), D_COL)
label(.95, 2.60, r"$L_{\mathrm{in},C}$", FM, C_COL, ha="left")
label(2.30, .40, r"$L_{\mathrm{in},D}$", FM, D_COL)

# 操作時底盤通過段（實線）與後續路程
ax.plot([c_in[0], c_out[0]], [c_in[1], c_out[1]], color=C_COL, lw=1.6, zorder=3)
ax.plot([d_in[0], d_out[0]], [d_in[1], d_out[1]], color=D_COL, lw=1.6, zorder=3)
arrow((2.95, 4.35), c_out, C_COL, 1.2, 9)
arrow((5.02, 1.65), d_out, D_COL, 1.2, 9)
c_route = [c_out, (2.95, 5.57), (3.32, 5.95), goal]
d_route = [d_out, (7.65, 1.65), (7.65, 5.62), (8.65, 5.62), goal]   # 從下方接到目標，不與 C 的路徑重疊
dashed(c_route, C_COL)
dashed(d_route, D_COL)
arrow((6.50, 5.95), (6.85, 5.95), C_COL)
arrow((7.65, 4.20), (7.65, 4.58), D_COL)
label(5.12, 6.27, r"$L_{\mathrm{next},C}$", FM, C_COL)
label(7.92, 3.72, r"$L_{\mathrm{next},D}$", FM, D_COL, ha="left")

# 底盤位姿與候選
base(current, np.pi / 2, INK, current=True)
base(c, 0, C_COL)
base(d, np.pi / 2, D_COL)
label(.00, .02, "目前底盤位姿", ha="left")             # 中文與數學分開，mathtext 不會退回標楷
label(1.70, .00, r"$b_k$", FM, INK, ha="left")
label(.02, 4.50, "可行候選 C", color=C_COL, ha="left")
leader((1.55, 4.42), (2.65, 3.96), C_COL)
label(4.05, .40, "可行候選 D", color=D_COL, ha="left")
leader((4.40, .58), (4.38, 1.37), D_COL)

# 兩個可行候選的手臂構型（示意）
for pts, col, ls in [([c, (3.25, 4.40), (3.92, 4.25), target], C_COL, "-"),
                     ([d, (4.12, 2.25), (4.83, 3.05), target], D_COL, "--")]:
    pts = np.asarray(pts, float)
    ax.plot(pts[:, 0], pts[:, 1], color="white", lw=3.6, zorder=6)
    ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.5, ls=ls, zorder=7)
    ax.scatter(pts[:-1, 0], pts[:-1, 1], s=14, fc="white", ec=col, lw=.8, zorder=8)
label(3.64, 5.30, r"$q_{a,C}$", FM, C_COL)
leader((3.62, 5.10), (3.57, 4.34), C_COL)
label(5.55, 2.45, r"$q_{a,D}$", FM, D_COL)
leader((5.25, 2.47), (4.47, 2.60), D_COL)

# 下一任務目標（只表示位置）
ax.plot(*goal, marker="D", ms=6, mfc="white", mec=INK, mew=1.1, zorder=12)
label(8.65, 6.88, "下一任務目標\n抽屜操作區")
leader((8.65, 6.48), (8.65, 6.10))

# 不可行候選 A、B
a_, b_ = (1.08, 5.74), (6.75, 3.00)
base(a_, 0, REJ)
label(.02, 6.95, "不可行候選 A\n未滿足手臂可達條件", ha="left", va="top")
leader((1.08, 6.28), (1.08, 6.06), REJ)
base(b_, np.pi / 2, REJ)
ax.add_patch(Circle(b_, .46, fill=False, ec=REJ, lw=.7, ls=(0, (1, 2)), zorder=4))
ax.plot([7.10, 7.32, 7.32, 7.23], [3.12, 3.12, 5.42, 5.42], color=REJ, lw=.7, zorder=10)
label(7.20, 5.78, "不可行候選 B\n底盤淨空不足", ha="right", va="top")

# 版面檢查：文字不得超出畫布，也不得彼此重疊；後續路程不穿過茶几
fig.canvas.draw()
rd = fig.canvas.get_renderer()
fw, fh = fig.canvas.get_width_height()
boxes = [(t.get_text(), t.get_window_extent(rd)) for t in texts]
bad = [s for s, b in boxes if b.x0 < 0 or b.y0 < 0 or b.x1 > fw or b.y1 > fh]
for i in range(len(boxes)):
    for j in range(i + 1, len(boxes)):
        if boxes[i][1].overlaps(boxes[j][1]):
            bad.append(f"{boxes[i][0]} ↔ {boxes[j][0]}")
for route in (c_route, d_route):
    for p0, p1 in zip(route, route[1:]):
        pts = np.linspace(p0, p1, 101)
        assert not np.any((pts[:, 0] >= 4.10) & (pts[:, 0] <= 6.85) & (pts[:, 1] >= 2.90) & (pts[:, 1] <= 5.00))
if bad:
    raise SystemExit("版面問題：" + "｜".join(bad))
for ext in ("png", "pdf"):
    fig.savefig(HERE / f"base_selection_next_task.{ext}", dpi=300)
print(HERE / "base_selection_next_task.png", f"{W:.2f}×{H:.2f} in")
