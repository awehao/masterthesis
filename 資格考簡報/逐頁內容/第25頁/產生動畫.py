#!/usr/bin/env python3
"""第 25 頁左圖（論文圖 3.7 底盤選位候選篩選與任務銜接）的動畫版。

幾何與畫法同論文圖程式（預口試論文/overleaf/figsrc/ch03/build_base_selection_next_task_thesis.py），原理示意、未計算實際成本。
播放：
  1. 只有目前底盤、茶几與操作目標、下一任務目標；
  2. 不可行候選 A（手臂不可達）、B（底盤淨空不足）出現；
  3. 可行候選 C、D 與手臂構型出現；
  4. 兩個可行候選的進入路程、通過段與後續路程同時畫出（比較 L_in＋L_next）；
  5. 底盤沿 C 的路線移動：進入時轉向，通過段中手臂伸出、抓到目標後收回（目標隨夾爪收進車尾），
     不停車接著走後續路程到下一任務目標（移動時先隱藏 C 的靜態手臂構型，避免和移動中的手臂重疊）。C 是圖中手臂畫實線的候選；路程比 D 短，示意選位結果。
走完的畫面＝原圖。播放順序：終點畫面（第一格）→ 1 → 5 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_底盤選位候選篩選與任務銜接_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import 動畫共用 as A                                                 # noqa: E402

KAIU = HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(str(KAIU))
plt.rcParams.update({"font.family": ["STIXGeneral", font_manager.FontProperties(fname=str(KAIU)).get_name()],
                     "mathtext.fontset": "stix", "savefig.facecolor": "white"})
INK, MUTED, C_COL, D_COL, REJ = "#1f252c", "#4a525c", "#214D70", "#6f7782", "#6f676c"
FS, FM = 11, 12.5
X0, X1, Y0, Y1 = -0.10, 10.05, -0.30, 7.35
W = 5.8
H = W * (Y1 - Y0) / (X1 - X0)

TARGET = np.array((4.55, 3.85))
CURRENT, C, D = np.array((.90, .70)), np.array((2.95, 3.85)), np.array((4.55, 1.65))
C_IN, C_OUT = np.array((2.95, 3.10)), np.array((2.95, 4.65))
D_IN, D_OUT = np.array((3.80, 1.65)), np.array((5.35, 1.65))
GOAL = np.array((8.65, 5.95))
C_ARM = np.array([C, (3.25, 4.40), (3.92, 4.25), TARGET], float)
D_ARM = np.array([D, (4.12, 2.25), (4.83, 3.05), TARGET], float)


def bez(p0, p1, p2, p3, n=60):
    t = np.linspace(0, 1, n)[:, None]
    p0, p1, p2, p3 = map(np.asarray, (p0, p1, p2, p3))
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3


LIN_C = bez((.90, 1.02), (1.45, 1.48), (2.45, 2.30), C_IN)
LIN_D = bez((1.22, .70), (2.20, .70), (3.10, 1.38), D_IN)
PASS_C = np.array([C_IN, C_OUT]); PASS_D = np.array([D_IN, D_OUT])
NEXT_C = np.array([C_OUT, (2.95, 5.57), (3.32, 5.95), GOAL])
NEXT_D = np.array([D_OUT, (7.65, 1.65), (7.65, 5.62), (8.65, 5.62), GOAL])


def cut(pts, r):
    """折線前 r 比例（依弧長）。"""
    pts = np.asarray(pts, float)
    if r >= 1:
        return pts
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = r * seg.sum(); out = [pts[0]]
    for p, q, L in zip(pts[:-1], pts[1:], seg):
        if s <= L:
            out.append(p + (q - p) * (s / L if L else 0)); break
        out.append(q); s -= L
    return np.array(out)


# 機器人沿 C 的路線：起點中心 → 進入曲線 → 通過段 → 後續路程
ROUTE = np.vstack([CURRENT, LIN_C, PASS_C[1:], NEXT_C[1:]])
_seg = np.linalg.norm(np.diff(ROUTE, axis=0), axis=1)
_w = np.where((ROUTE[:-1, 0] == 2.95) & (ROUTE[1:, 0] == 2.95) & (ROUTE[:-1, 1] < C_OUT[1] - 1e-6)
              & (ROUTE[:-1, 1] >= C_IN[1] - 1e-6), 2.2, 1.0)   # 通過段放慢（時間權重）
_tcum = np.r_[0, np.cumsum(_seg * _w)] / np.sum(_seg * _w)


T_IN, T_OUT = _tcum[len(LIN_C)], _tcum[len(LIN_C) + 1]          # 到達通過段起點、終點的時間進度


def robot_at(m):
    """m＝0–1 的時間進度 → 底盤位置、朝向、手臂伸出比例、目標是否已抓起。"""
    p = np.array([np.interp(m, _tcum, ROUTE[:, 0]), np.interp(m, _tcum, ROUTE[:, 1])])
    if m < T_IN:                                                     # 進入：由朝上轉成朝向茶几
        return p, np.pi / 2 * (1 - m / T_IN), 0.0, False
    if m <= T_OUT:                                                   # 通過段：伸手、抓取、收回
        y = p[1]
        if y <= C[1]:
            return p, 0.0, float(np.clip((y - C_IN[1]) / (C[1] - C_IN[1]), 0, 1)), False
        return p, 0.0, float(np.clip(1 - (y - C[1]) / (C_OUT[1] - C[1]), 0, 1)), True
    return p, 0.0, 0.0, True                                         # 後續路程：目標已收進車尾


def figure(st):
    """st＝None：原圖；否則 (階段, 路線進度 r, 機器人時間進度 m 或 -1)。"""
    stage, r, m = (9, 1.0, -1.0) if st is None else st
    fig = plt.figure(figsize=(W, H), dpi=300)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(X0, X1), ylim=(Y0, Y1), aspect="equal")
    ax.axis("off")

    def label(x, y, s, size=FS, color=INK, **kw):
        o = dict(ha="center", va="center", zorder=12); o.update(kw)
        ax.text(x, y, s, fontsize=size, color=color, linespacing=1.25, **o)

    def leader(p, q, color=MUTED):
        ax.plot([p[0], q[0]], [p[1], q[1]], color=color, lw=.7, zorder=9)

    def arrow(p0, p1, color, width=1.0, scale=9, zorder=4):
        ax.add_patch(FancyArrowPatch(tuple(p0), tuple(p1), arrowstyle="-|>", mutation_scale=scale, lw=width,
                                     color=color, zorder=zorder, shrinkA=0, shrinkB=0))

    def base(p, theta, color, current=False, lw=1.2, z=5):
        x, y = p
        ax.add_patch(Circle((x, y), .32, fc="white", ec=color, lw=lw,
                            ls="-" if current else (0, (4, 2.5)), zorder=z))
        arrow((x - .10 * np.cos(theta), y - .10 * np.sin(theta)),
              (x + .23 * np.cos(theta), y + .23 * np.sin(theta)), color, .9, 8, z + 1)

    def dashed(pts, color):
        pts = np.asarray(pts, float)
        if len(pts) > 1:
            ax.plot(pts[:, 0], pts[:, 1], color=color, lw=1.2, ls=(0, (5, 3)), zorder=2)

    moving = m >= 0
    held = False
    if moving:
        rp, rth, ext, held = robot_at(m)

    # 茶几與操作目標
    ax.add_patch(Rectangle((4.10, 2.90), 2.75, 2.10, fc="#F1F2F4", ec="#9299A1", lw=.9, zorder=1))
    label(5.48, 4.66, "茶几平面投影", color=MUTED)
    if not held:
        ax.add_patch(Circle(tuple(TARGET), .13, fc="white", ec=INK, lw=1.0, zorder=10))
        ax.plot(*TARGET, marker="+", ms=7, mew=.9, color=INK, zorder=11)
    label(5.86, 3.86, "視覺估測之\n操作目標")
    leader((4.68, 3.85), (5.18, 3.86))

    # 路程（進入、通過段、後續）
    if stage >= 4:
        dashed(cut(LIN_C, r), C_COL); dashed(cut(LIN_D, r), D_COL)
        pc, pd = cut(PASS_C, r), cut(PASS_D, r)
        if len(pc) > 1:
            ax.plot(pc[:, 0], pc[:, 1], color=C_COL, lw=1.6, zorder=3)
            ax.plot(pd[:, 0], pd[:, 1], color=D_COL, lw=1.6, zorder=3)
        dashed(cut(NEXT_C, r), C_COL); dashed(cut(NEXT_D, r), D_COL)
        if r >= 1:
            arrow((2.57, 2.57), (2.73, 2.80), C_COL)
            arrow((3.17, 1.27), (3.40, 1.42), D_COL)
            label(.95, 2.60, r"$L_{\mathrm{in},C}$", FM, C_COL, ha="left")
            label(2.30, .40, r"$L_{\mathrm{in},D}$", FM, D_COL)
            arrow((2.95, 4.35), C_OUT, C_COL, 1.2, 9)
            arrow((5.02, 1.65), D_OUT, D_COL, 1.2, 9)
            arrow((6.50, 5.95), (6.85, 5.95), C_COL)
            arrow((7.65, 4.20), (7.65, 4.58), D_COL)
            label(5.12, 6.27, r"$L_{\mathrm{next},C}$", FM, C_COL)
            label(7.92, 3.72, r"$L_{\mathrm{next},D}$", FM, D_COL, ha="left")

    # 目前底盤
    if not moving:
        base(CURRENT, np.pi / 2, INK, current=True)
    label(.00, .02, "目前底盤位姿", ha="left")
    label(1.70, .00, r"$b_k$", FM, INK, ha="left")

    # 可行候選 C、D
    if stage >= 3:
        base(C, 0, C_COL); base(D, np.pi / 2, D_COL)
        label(.02, 4.50, "可行候選 C", color=C_COL, ha="left")
        leader((1.55, 4.42), (2.65, 3.96), C_COL)
        label(4.05, .40, "可行候選 D", color=D_COL, ha="left")
        leader((4.40, .58), (4.38, 1.37), D_COL)
        for pts, col, ls in [(C_ARM, C_COL, "-"), (D_ARM, D_COL, "--")][1 if moving else 0:]:   # 移動中 C 的手臂由實際移動的底盤畫
            ax.plot(pts[:, 0], pts[:, 1], color="white", lw=3.6, zorder=6)
            ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.5, ls=ls, zorder=7)
            ax.scatter(pts[:-1, 0], pts[:-1, 1], s=14, fc="white", ec=col, lw=.8, zorder=8)
        if not moving:
            label(3.64, 5.30, r"$q_{a,C}$", FM, C_COL)
            leader((3.62, 5.10), (3.57, 4.34), C_COL)
        label(5.55, 2.45, r"$q_{a,D}$", FM, D_COL)
        leader((5.25, 2.47), (4.47, 2.60), D_COL)

    # 下一任務目標
    ax.plot(*GOAL, marker="D", ms=6, mfc="white", mec=INK, mew=1.1, zorder=12)
    label(8.65, 6.88, "下一任務目標\n抽屜操作區")
    leader((8.65, 6.48), (8.65, 6.10))

    # 不可行候選 A、B
    if stage >= 2:
        a_, b_ = (1.08, 5.74), (6.75, 3.00)
        base(a_, 0, REJ)
        label(.02, 6.95, "不可行候選 A\n未滿足手臂可達條件", ha="left", va="top")
        leader((1.08, 6.28), (1.08, 6.06), REJ)
        base(b_, np.pi / 2, REJ)
        ax.add_patch(Circle(b_, .46, fill=False, ec=REJ, lw=.7, ls=(0, (1, 2)), zorder=4))
        ax.plot([7.10, 7.32, 7.32, 7.23], [3.12, 3.12, 5.42, 5.42], color=REJ, lw=.7, zorder=10)
        label(7.20, 5.78, "不可行候選 B\n底盤淨空不足", ha="right", va="top")

    # 移動中的底盤（實線、較粗）與手臂
    if moving:
        ax.add_patch(Circle(tuple(rp), .32, fc="#eaf1f7", ec=C_COL, lw=1.9, zorder=14))
        arrow(rp - .10 * np.array([np.cos(rth), np.sin(rth)]), rp + .23 * np.array([np.cos(rth), np.sin(rth)]),
              C_COL, 1.1, 8, 15)
        if ext > 0.02:
            off = C_ARM - C
            w = np.array([0, 1 / 3, 2 / 3, 1])[:, None]
            pts = rp + ext * (off + w * (C - rp))
            ax.plot(pts[:, 0], pts[:, 1], color="white", lw=4.2, zorder=16)
            ax.plot(pts[:, 0], pts[:, 1], color=C_COL, lw=2.0, zorder=17)
            ax.scatter(pts[:-1, 0], pts[:-1, 1], s=16, fc="white", ec=C_COL, lw=.9, zorder=18)
            if held:                                                 # 抓起後目標跟著夾爪
                ax.add_patch(Circle(tuple(pts[-1]), .13, fc="white", ec=INK, lw=1.0, zorder=19))
                ax.plot(*pts[-1], marker="+", ms=7, mew=.9, color=INK, zorder=20)
    return fig


def main():
    seq = [None] * A.frames(2.0)
    seq += [(1, 0.0, -1.0)] * A.frames(0.6)
    seq += [(2, 0.0, -1.0)] * A.frames(0.8)
    seq += [(3, 0.0, -1.0)] * A.frames(0.8)
    seq += [(4, round(r, 4), -1.0) for r in A.ramp(1.4, 0.0, 1.0)]
    seq += [(4, 1.0, -1.0)] * A.frames(0.5)
    seq += [(4, 1.0, round(mm, 4)) for mm in A.ramp(4.2, 0.0, 1.0)]
    seq += [(4, 1.0, 1.0)] * A.frames(0.4)
    A.build(HERE, "左_底盤選位候選篩選與任務銜接_動畫", figure, seq, width_px=1300, colors=64)


if __name__ == "__main__":
    main()
