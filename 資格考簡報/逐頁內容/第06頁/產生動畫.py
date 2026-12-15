#!/usr/bin/env python3
"""第 6 頁右圖（論文圖 3.2 設定點與實際關節位置）的動畫版。

畫法沿用論文圖程式（預口試論文/overleaf/figsrc/ch03/method_diagrams.py 的 setpoint_tracking），版面不變。
上方命令鏈固定；下方「命令停止後的三個時刻」依時間依序出現：
  (a) 命令剛停止，實際位置還落在設定點後面；
  (b) 時間軸上的游標往右走，關節由 (a) 的位置繼續轉向設定點；
  (c) 再往右，關節幾乎追到設定點。
關節角照原圖的指數趨近（每步剩下 0.88 倍差距）連續內插。播完的畫面＝原圖。
播放順序：終點畫面（第一格）→ 只剩上方命令鏈 → 依序出現 (a)(b)(c) → 循環。
投影片上的圖左側裁掉 2.2%（PowerPoint 裁切設定），換成 GIF 後同一裁切照樣套用。
用法：/usr/bin/python3 產生動畫.py
輸出：右_設定點與實際關節位置_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.patches import Arc, Circle, Rectangle                 # noqa: E402
from method_diagrams import GRAY, INK, LIGHT, arrow, line, node, plain, plt, text   # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

ACC = "#840684"
TARGET = np.deg2rad(70)
MOMENTS = [(0, "(a)"), (5, "(b)"), (25, "(c)")]
PANEL_X = [.035 + i * .323 for i in range(3)]


def q_of(j):
    return TARGET + (np.deg2rad(10) - TARGET) * (.88 ** j)


def figure(st):
    """st＝None：原圖；否則 (已出現的格數 n, 最後一格的 j, 時間軸游標 x)。"""
    fig = plt.figure(figsize=(7.2, 4.35))
    top = plain(fig, [.025, .70, .95, .27], (0, 12), (0, 2))
    for x, title, detail in [(1.8, "命令 $u_a$", "設定點的變化率"),
                             (6., "位置設定點 $s_a$", "控制器要求的位置"),
                             (10.2, "實際位置 $q_a$", "關節量測的位置")]:
        node(top, x, 1, 3.35, 1.22, title, detail)
    arrow(top, (3.475, 1), (4.325, 1)); text(top, 3.9, 1.52, "積分", 9.8)
    arrow(top, (7.675, 1), (8.525, 1)); text(top, 8.1, 1.52, "追蹤", 9.8)
    ov = plain(fig, [0, 0, 1, 1], (0, 1), (0, 1))
    line(ov, [(.025, .655), (.975, .655)], color=GRAY, lw=.6)
    text(ov, .03, .605, "命令停止後（$u_a=0$）的三個時刻", 10.4, ha="left")
    line(ov, [(.50, .605), (.56, .605)], color=GRAY, ls="--", lw=1.7)
    text(ov, .57, .605, "設定點 $s_a$", 9.8, ha="left")
    line(ov, [(.745, .605), (.805, .605)], lw=4.2)
    text(ov, .815, .605, "實際位置 $q_a$", 9.8, ha="left")
    arrow(ov, (.06, .045), (.955, .045), lw=1.0, scale=9)
    text(ov, .955, .085, "時間", 9.8, ha="right")
    n_show, j_last, cur = (3, None, None) if st is None else st
    for i, (j, title) in enumerate(MOMENTS[:n_show]):
        live = st is not None and i == n_show - 1
        jj = j_last if live else j
        ax = plain(fig, [PANEL_X[i], .17, .285, .39], (-.45, 1.30), (-.25, 1.45), True)
        text(ax, .5, -.13, title, 10.8, transform=ax.transAxes)
        pivot = np.array([0., 0.]); q = q_of(jj)
        s_end = 1.20 * np.array([np.cos(TARGET), np.sin(TARGET)])
        q_end = 1.20 * np.array([np.cos(q), np.sin(q)])
        ax.add_patch(Rectangle((-.24, -.14), .48, .27, ec=INK, fc=LIGHT, lw=.9, zorder=2))
        line(ax, [pivot, s_end], color=GRAY, ls="--", lw=1.7, zorder=5)
        line(ax, [pivot, q_end], lw=4.2, zorder=6)
        ax.add_patch(Circle(pivot, .075, ec=INK, fc="white", lw=1.2, zorder=8))
        ax.add_patch(Circle(q_end, .035, ec=INK, fc="white", lw=.9, zorder=8))
        if i < 2 and not (live and jj < j):
            q = q_of(j)
            a1 = q + .06; a2 = min(TARGET - .08, q + .50); r = .47
            ax.add_patch(Arc(pivot, 2 * r, 2 * r, theta1=np.rad2deg(a1), theta2=np.rad2deg(a2), lw=1))
            arrow(ax, r * np.array([np.cos(a2 - .10), np.sin(a2 - .10)]),
                  r * np.array([np.cos(a2), np.sin(a2)]), lw=1, scale=7)
    if cur is not None:
        ov.plot(cur, .045, "o", ms=6.5, color=ACC, zorder=20)
    return fig


def main():
    cx = [x + .285 / 2 for x in PANEL_X]
    seq = [None] * A.frames(2.0)
    seq += [(0, None, round(.06, 4))] * A.frames(0.5)
    seq += [(1, 0, round(c, 4)) for c in A.ramp(0.6, .06, cx[0])]
    seq += [(1, 0, round(cx[0], 4))] * A.frames(0.5)
    seq += [(2, round(j, 3), round(c, 4)) for j, c in zip(A.ramp(1.6, 0, 5), A.ramp(1.6, cx[0], cx[1]))]
    seq += [(2, 5, round(cx[1], 4))] * A.frames(0.5)
    seq += [(3, round(j, 3), round(c, 4)) for j, c in zip(A.ramp(2.4, 5, 25), A.ramp(2.4, cx[1], cx[2]))]
    seq += [(3, 25, round(cx[2], 4))] * A.frames(0.4)
    A.build(HERE, "右_設定點與實際關節位置_動畫", figure, seq)


if __name__ == "__main__":
    main()
