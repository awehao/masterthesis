#!/usr/bin/env python3
"""第 21 頁左圖：論文圖 3.3 障礙追蹤卡爾曼循環（原圖）動畫＋下方場景圖解（上下版）。

12/15 Howard 依序：「21 頁動畫更新希望搭配圖解」…「卡爾曼圖加入機器人的位置，然後整體上下不要變寬」（做成左右版）
→「我要原圖」「我指的是原圖加動畫」→「21 沒有給我圖解啊，你左右版的變成上下版就好」。
上：論文圖 3.3 原樣（畫法沿用 build_condensed_figures.py 的 kalman_cycle），估測點＋不確定圈走一輪
    （圈大小示意 P 的大小）；群集中心量測 y_g 由上方箭頭進入。
下：左右版的場景圖解改成橫條（高度壓低），與上方同步：
    1 預測：估測點依 v̂Δτ 往前推，圈變大（P⁻）；
    2 量測：機器人上的光達打到障礙物面向機器人的表面（表面點，給 CBF），分群取中心 y_g（給卡爾曼）；
    3 更新：估測拉向量測（r_g 乘 K_g），圈縮小（P⁺），預測留灰色虛線圈；
    4 回授：更新結果是下一次預測的起點。
    障礙物前一時刻位置畫虛線輪廓，前次估測貼著它；預測只略落後現在位置。各步說明出現在場景右側。
    幾何、增益（0.65）、圈大小皆為示意，一步的位移放大以便看見。
終點畫面（第一格）＝上半原圖＋下半完整場景（直接標示 x̂⁻、更新 x̂⁺、表面點、中心 y_g）。
播放：終點畫面 → 起點 → 一輪 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_障礙追蹤卡爾曼循環_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.font_manager import FontProperties                   # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch                # noqa: E402
from build_condensed_figures import GRAY, INK, arrow, box, path, plt, txt   # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

PURPLE, LAV, ACC, OBJ = "#5b3a9b", "#ede7f6", "#840684", "#dcd9e0"
FP = FontProperties(fname=str(HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"))
FP.set_math_fontfamily("stix")
W, LOOP_H, SH = 5.8, 1.75, 1.05                                      # 上：原圖 5.8×1.75 in；下：場景橫條高 SH
FIG_H = LOOP_H + SH
R_SMALL, R_BIG = .12, .25
FEED = np.array([(7.55, .925), (7.55, .38), (2.30, .38), (2.30, .925)])

# ---- 場景（座標：英吋，下半 5.8 × SH）
OBS0, OBS1, R_OBS = np.array([1.00, .64]), np.array([2.75, .64]), .21   # 障礙物：前一時刻、現在
E0 = np.array([.97, .61])                                            # 前次估測（貼著前一時刻位置）
EM = np.array([2.49, .61])                                           # 預測（略落後）
ROBOT = np.array([2.02, .15])                                        # 機器人（光達在上面）
_a0 = np.arctan2(*(ROBOT - OBS1)[::-1])
ANG = _a0 + np.deg2rad(np.linspace(-45, 45, 5))
LASER = OBS1 + R_OBS * np.c_[np.cos(ANG), np.sin(ANG)]              # 表面點：面向機器人的回波
Y = LASER.mean(axis=0)                                               # 群集中心 y_g
K = .65
EP = EM + K * (Y - EM)
SR_PREV, SR_PRED, SR_UPD = .08, .27, .12
CAP_X, CAP_Y = 3.62, .56
CAPTION = {"pred": "1　預測：往前推一步，圈變大",                    # 標楷體沒有圈號字，用數字
           "meas": "2　量測：打到表面，取中心 $y_g$",
           "upd": "3　更新：拉向量測，圈變小",
           "fb": "4　更新結果是下次預測起點"}


def along(pts, u):
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = u * seg.sum()
    for (p, q), L in zip(zip(pts[:-1], pts[1:]), seg):
        if s <= L:
            return p + (q - p) * (s / L)
        s -= L
    return pts[-1]


def lerp(a, b, s):
    return np.asarray(a, float) + (np.asarray(b, float) - np.asarray(a, float)) * s


def arw(ax, p, q, color=INK, lw=.85, ms=8, z=8):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle="-|>", mutation_scale=ms, lw=lw, color=color,
                                 shrinkA=0, shrinkB=0, zorder=z))


def state(ph, s):
    """(階段, 進度) → 上半 token、下半場景。"""
    st = dict(tok=None, r=R_SMALL, hp=False, hu=False, my=-1.0,
              obs=OBS1, est=EP, er=SR_UPD, vec=1.0, laser=len(LASER), meas=True,
              ghost=True, resid=True, cap=None)
    if ph == "final":
        return st
    st.update(ghost=False, resid=False, cap="pred")
    if ph == "start":
        st.update(tok=FEED[-1], obs=OBS0, est=E0, er=SR_PREV, vec=0.0, laser=0, meas=False)
    elif ph == "p1":                                                 # 預測：圈變大
        st.update(tok=FEED[-1], r=lerp(R_SMALL, R_BIG, s), hp=True, obs=lerp(OBS0, OBS1, s),
                  est=lerp(E0, EM, s), er=lerp(SR_PREV, SR_PRED, s), vec=s, laser=0, meas=False)
    elif ph == "p2":                                                 # 送到量測更新
        st.update(tok=(lerp(4.30, 5.40, s), 1.65), r=R_BIG, est=EM, er=SR_PRED, laser=0, meas=False)
    elif ph == "p3":                                                 # 量測：先打雷射、取中心，再由上方進入
        st.update(tok=(5.40, 1.65), r=R_BIG, est=EM, er=SR_PRED,
                  laser=int(round(min(1, 1.6 * s) * len(LASER))), meas=s > .55,
                  my=float(lerp(2.72, 2.30, (s - .55) / .45)) if s > .55 else -1.0, cap="meas")
    elif ph == "p4":                                                 # 更新：圈縮小
        st.update(tok=(5.40, 1.65), r=lerp(R_BIG, R_SMALL, s), hu=True, est=lerp(EM, EP, s),
                  er=lerp(SR_PRED, SR_UPD, s), ghost=True, resid=True, cap="upd")
    elif ph == "p5":                                                 # 回授
        st.update(tok=along(FEED, s), ghost=True, resid=True, cap="fb")
    elif ph == "end":
        st.update(tok=FEED[-1], ghost=True, resid=True, cap="fb")
    return st


def loop_panel(ax, st):
    """論文圖 3.3 原樣＋估測點／不確定圈。"""
    ax.set(xlim=(0, 10), ylim=(0, 3)); ax.axis("off")
    r1 = box(ax, 2.30, 1.65, 4.0, 1.45,
             "\n" + r"$\hat{x}_g^{-}=F_g\hat{x}^{+}_{g,\rm prev}$" + "\n" +
             r"$P_g^{-}=F_gP^{+}_{g,\rm prev}F_g^{\mathsf{T}}+Q_g$", 11)
    txt(ax, 2.30, 2.03, "狀態預測", 11, chinese=True)
    r2 = box(ax, 7.55, 1.65, 4.3, 1.45,
             "\n" + r"$r_g=y_g-H_g\hat{x}_g^{-}$" + "\n" +
             r"$\hat{x}_g^{+}=\hat{x}_g^{-}+K_gr_g$", 11)
    txt(ax, 7.55, 2.03, "量測更新", 11, chinese=True)
    for r, on in ((r1, st["hp"]), (r2, st["hu"])):
        if on:
            r.set_facecolor(LAV); r.set_edgecolor(PURPLE); r.set_linewidth(1.4)
    arrow(ax, (4.30, 1.65), (5.40, 1.65))
    txt(ax, 4.85, 2.05, r"$\hat{x}_g^{-},P_g^{-}$", 11)
    txt(ax, 7.30, 2.80, "群集中心量測", 11, chinese=True, ha="right")
    txt(ax, 7.40, 2.80, r"$y_g$", 11, ha="left")
    arrow(ax, (7.55, 2.58), (7.55, 2.39))
    path(ax, [(7.55, .925), (7.55, .38), (2.30, .38)])
    arrow(ax, (2.30, .38), (2.30, .925))
    txt(ax, 4.90, .43, r"$\hat{x}_g^{+},P_g^{+}$", 11, bbox=dict(fc="white", ec="none", pad=2))
    if st["tok"] is not None:
        x, y = st["tok"]; r = st["r"]
        ax.add_patch(Circle((x, y), r, fc=PURPLE, alpha=.16, ec="none", zorder=12))
        ax.add_patch(Circle((x, y), r, fc="none", ec=PURPLE, lw=1.1, ls=(0, (3, 1.6)), zorder=13))
        ax.plot(x, y, "o", ms=4.6, color=PURPLE, zorder=14)
        if st["my"] >= 0:
            ax.plot(7.55, st["my"], "x", ms=6.5, mew=1.8, color=ACC, zorder=14)


def scene_panel(ax, st, final):
    ax.set(xlim=(0, W), ylim=(0, SH), aspect="equal"); ax.axis("off")
    ax.plot([.05, W - .05], [SH - .01] * 2, color="#d8d4de", lw=.8)
    if not final and st["cap"]:
        txt(ax, CAP_X, CAP_Y, CAPTION[st["cap"]], 10, fontproperties=FP, color=PURPLE, ha="left")
    # 機器人（底盤＋車頭方向＋光達）
    ax.add_patch(Circle(tuple(ROBOT), .13, fc="white", ec=INK, lw=1.0, zorder=6))
    head = (OBS1 - ROBOT) / np.linalg.norm(OBS1 - ROBOT)
    arw(ax, ROBOT - .05 * head, ROBOT + .10 * head, INK, .8, 6, 7)
    txt(ax, ROBOT[0] - .18, ROBOT[1], "機器人", 10, fontproperties=FP, ha="right")
    # 障礙物：前一時刻（虛線）、現在
    if np.linalg.norm(np.asarray(st["obs"]) - OBS0) > .02:
        ax.add_patch(Circle(tuple(OBS0), R_OBS, fc="none", ec=GRAY, lw=.8, ls=(0, (3, 2)), zorder=1))
        txt(ax, OBS0[0], OBS0[1] - .33, "前一時刻", 9.5, fontproperties=FP, color=GRAY)
    ax.add_patch(Circle(tuple(st["obs"]), R_OBS, fc=OBJ, ec=GRAY, lw=.9, zorder=2))
    txt(ax, st["obs"][0] + .05, st["obs"][1] + .31, "動態障礙物", 10, fontproperties=FP)
    # 前次估測、v̂Δτ
    ax.add_patch(Circle(tuple(E0), SR_PREV, fc="none", ec=GRAY, lw=.8, ls=(0, (2, 1.5)), zorder=3))
    ax.plot(*E0, "o", ms=3.2, mfc="white", mec=GRAY, mew=.9, zorder=4)
    if st["vec"] > .02:
        tip = lerp(E0, EM, st["vec"])
        arw(ax, E0 + [SR_PREV + .02, 0], tip - [.03, 0], GRAY, .8, 7, 5)
        if st["vec"] > .6:
            txt(ax, (E0[0] + EM[0]) / 2 - .10, E0[1] + .11, r"$\hat v_g\Delta\tau$", 10, color=GRAY)
    # 預測（更新後留灰色虛線圈）
    if st["ghost"]:
        ax.add_patch(Circle(tuple(EM), SR_PRED, fc="none", ec=GRAY, lw=.9, ls=(0, (3, 2)), zorder=3))
        ax.plot(*EM, "o", ms=3.4, color=GRAY, zorder=4)
    # 表面點（雷射回波）與群集中心
    for p in LASER[:st["laser"]]:
        ax.plot([ROBOT[0], p[0]], [ROBOT[1], p[1]], color=ACC, lw=.45, alpha=.45, zorder=5)
        ax.plot(*p, marker="x", ms=3.0, mew=.8, color=ACC, zorder=6)
    if st["meas"]:
        ax.plot(*Y, marker="x", ms=6.5, mew=1.6, color=ACC, zorder=8)
    if st["resid"]:
        arw(ax, EM, Y, ACC, .7, 6, 7)
    # 目前估測（紫）
    e, r = st["est"], st["er"]
    ax.add_patch(Circle(tuple(e), r, fc=PURPLE, alpha=.16, ec="none", zorder=9))
    ax.add_patch(Circle(tuple(e), r, fc="none", ec=PURPLE, lw=1.1, zorder=10))
    ax.plot(*e, "o", ms=3.6, color=PURPLE, zorder=11)
    if final:                                                        # 靜態圖直接標示
        txt(ax, EM[0] - .33, EM[1] + .24, r"$\hat{x}_g^{-}$", 10, color=GRAY)
        lx = OBS1[0] + .50
        for y, s, c, tgt in [(.80, r"更新 $\hat{x}_g^{+}$", PURPLE, (EP[0] + SR_UPD * .8, EP[1])),
                             (.52, "表面點", ACC, (LASER[-1][0] + .03, LASER[-1][1])),
                             (.26, r"中心 $y_g$", ACC, (Y[0] + .05, Y[1] - .02))]:
            txt(ax, lx + .03, y, s, 9.5, fontproperties=FP, color=c, ha="left")
            ax.plot([lx, tgt[0]], [y, tgt[1]], color=c, lw=.5)


def figure(key):
    ph, s = key
    st = state(ph, s)
    fig = plt.figure(figsize=(W, FIG_H))
    loop_panel(fig.add_axes([0, SH / FIG_H, 1, LOOP_H / FIG_H]), st)
    scene_panel(fig.add_axes([0, 0, 1, SH / FIG_H]), st, ph == "final")
    return fig


def main():
    seq = [("final", 0.0)] * A.frames(2.4) + [("start", 0.0)] * A.frames(0.5)
    for ph, dur in [("p1", 1.4), ("p2", 0.8), ("p3", 1.4), ("p4", 1.4), ("p5", 1.6)]:
        seq += [(ph, round(v, 4)) for v in A.ramp(dur)]
    seq += [("end", 1.0)] * A.frames(0.6)
    A.build(HERE, "左_障礙追蹤卡爾曼循環_動畫", figure, seq)


if __name__ == "__main__":
    main()
