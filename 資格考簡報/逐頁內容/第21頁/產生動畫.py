#!/usr/bin/env python3
"""第 21 頁左圖（論文圖 3.3 障礙追蹤卡爾曼循環）的動畫版。

畫法沿用論文圖程式（預口試論文/overleaf/figsrc/ch03/build_condensed_figures.py 的 kalman_cycle），版面不變。
動畫用一個「估測點＋不確定圈」走一輪循環（圈的大小示意 P 的大小，不是實際數值）：
  1. 狀態預測方塊亮起，圈變大（預測後不確定變大，P⁻）；
  2. 帶著大圈沿箭頭送到量測更新；
  3. 群集中心量測 y_g 由上方進入；
  4. 量測更新方塊亮起，圈縮小（用量測修正後不確定變小，P⁺）；
  5. 帶著小圈沿下方回授線回到狀態預測，進入下一個週期。
走完的畫面＝原圖。播放順序：終點畫面（第一格）→ 起點 → 一輪 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_障礙追蹤卡爾曼循環_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.patches import Circle                                 # noqa: E402
from build_condensed_figures import arrow, box, path, plt, txt       # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

PURPLE, LAV, ACC = "#5b3a9b", "#ede7f6", "#840684"
R_SMALL, R_BIG = .12, .25
FEED = np.array([(7.55, .925), (7.55, .38), (2.30, .38), (2.30, .925)])


def along(pts, u):
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = u * seg.sum()
    for (p, q), L in zip(zip(pts[:-1], pts[1:]), seg):
        if s <= L:
            return p + (q - p) * (s / L)
        s -= L
    return pts[-1]


def figure(st):
    """st＝None：原圖；否則 (x, y, r, 亮預測, 亮更新, 量測 y 或 -1)。"""
    fig = plt.figure(figsize=(5.8, 1.75))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, 10), ylim=(0, 3))
    ax.axis("off")
    hp = hu = False
    if st is not None:
        _, _, _, hp, hu, _ = st
    r1 = box(ax, 2.30, 1.65, 4.0, 1.45,
             "\n" + r"$\hat{x}_g^{-}=F_g\hat{x}^{+}_{g,\rm prev}$" + "\n" +
             r"$P_g^{-}=F_gP^{+}_{g,\rm prev}F_g^{\mathsf{T}}+Q_g$", 11)
    txt(ax, 2.30, 2.03, "狀態預測", 11, chinese=True)
    r2 = box(ax, 7.55, 1.65, 4.3, 1.45,
             "\n" + r"$r_g=y_g-H_g\hat{x}_g^{-}$" + "\n" +
             r"$\hat{x}_g^{+}=\hat{x}_g^{-}+K_gr_g$", 11)
    txt(ax, 7.55, 2.03, "量測更新", 11, chinese=True)
    if hp:
        r1.set_facecolor(LAV); r1.set_edgecolor(PURPLE); r1.set_linewidth(1.4)
    if hu:
        r2.set_facecolor(LAV); r2.set_edgecolor(PURPLE); r2.set_linewidth(1.4)
    arrow(ax, (4.30, 1.65), (5.40, 1.65))
    txt(ax, 4.85, 2.05, r"$\hat{x}_g^{-},P_g^{-}$", 11)
    txt(ax, 7.30, 2.80, "群集中心量測", 11, chinese=True, ha="right")
    txt(ax, 7.40, 2.80, r"$y_g$", 11, ha="left")
    arrow(ax, (7.55, 2.58), (7.55, 2.39))
    path(ax, [(7.55, .925), (7.55, .38), (2.30, .38)])
    arrow(ax, (2.30, .38), (2.30, .925))
    txt(ax, 4.90, .43, r"$\hat{x}_g^{+},P_g^{+}$",
        11, bbox=dict(fc="white", ec="none", pad=2))
    if st is not None:
        x, y, r, _, _, my = st
        ax.add_patch(Circle((x, y), r, fc=PURPLE, alpha=.16, ec="none", zorder=12))
        ax.add_patch(Circle((x, y), r, fc="none", ec=PURPLE, lw=1.1, ls=(0, (3, 1.6)), zorder=13))
        ax.plot(x, y, "o", ms=4.6, color=PURPLE, zorder=14)
        if my >= 0:
            ax.plot(7.55, my, "x", ms=6.5, mew=1.8, color=ACC, zorder=14)
    return fig


def main():
    def st(p, r, hp=False, hu=False, my=-1.0):
        return (round(float(p[0]), 3), round(float(p[1]), 3), round(float(r), 3), hp, hu, round(my, 3))

    start = FEED[-1]
    seq = [None] * A.frames(2.0) + [st(start, R_SMALL)] * A.frames(0.4)
    seq += [st(start, r, hp=True) for r in A.ramp(1.0, R_SMALL, R_BIG)]                 # 1. 預測：圈變大
    seq += [st((x, 1.65), R_BIG) for x in A.ramp(0.8, 4.30, 5.40)]                      # 2. 送到量測更新
    seq += [st((5.40, 1.65), R_BIG, my=y) for y in A.ramp(0.6, 2.72, 2.30)]             # 3. 量測進入
    seq += [st((5.40, 1.65), r, hu=True) for r in A.ramp(1.0, R_BIG, R_SMALL)]          # 4. 更新：圈縮小
    seq += [st(along(FEED, u), R_SMALL) for u in A.ramp(1.6, 0.0, 1.0)]                 # 5. 回授
    seq += [st(start, R_SMALL)] * A.frames(0.3)
    A.build(HERE, "左_障礙追蹤卡爾曼循環_動畫", figure, seq)


if __name__ == "__main__":
    main()
