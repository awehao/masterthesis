#!/usr/bin/env python3
"""第 21 頁左圖（論文圖 3.3 障礙追蹤卡爾曼循環）的動畫版＋場景圖解，維持原圖高度。

12/15 Howard 依序要求：「21 頁動畫更新希望搭配圖解」「預測出的位置差好多」「為什麼量測集中在左下」
「但我不是用表面點了」→「卡爾曼圖加入機器人的位置，然後整體上下不要變寬」。
因此畫布同原圖 5.8 × 1.75 in（投影片上 6.25 × 1.89 in，位置與下方標題、條列都不用動），左右並排：
  左：卡爾曼循環改成上下兩方塊（狀態預測在上、量測更新在下），式子同論文圖 3.3；
      估測點＋不確定圈沿 預測 → x̂⁻,P⁻ → 更新 → x̂⁺,P⁺ 回授 走一輪；量測 y_g 由右側場景接入。
  右：場景圖解，同步播放：
      1 預測：估測點依 v̂Δτ 往前推，不確定圈變大（P⁻）；
      2 量測：機器人上的光達打到障礙物面向機器人的表面（表面點，給 CBF），分群取中心 y_g（給卡爾曼）；
      3 更新：估測拉向量測（r_g 乘 K_g），圈縮小（P⁺），預測留灰色虛線圈；
      4 回授：更新結果是下一次預測的起點。
  障礙物前一時刻位置畫虛線輪廓，前次估測貼著它；預測只略落後於現在位置。
  幾何、增益（0.65）、圈大小皆為示意，一步的位移放大以便看見。
終點畫面（第一格）＝完整靜態圖（左循環＋右完整場景）。播放：終點畫面 → 起點 → 一輪 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_障礙追蹤卡爾曼循環_場景圖解_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.font_manager import FontProperties                   # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch                # noqa: E402
from build_condensed_figures import GRAY, INK, box, path, plt, txt   # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

PURPLE, LAV, ACC, OBJ = "#5b3a9b", "#ede7f6", "#840684", "#dcd9e0"
FP = FontProperties(fname=str(HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"))
FP.set_math_fontfamily("stix")
W, H = 5.8, 1.75                                                     # 同原圖；座標單位＝英吋

# ---- 左：直式循環（座標：英吋）
BX, BW, BH = 1.33, 2.16, .64
PRED_C, UPD_C = np.array([BX, 1.36]), np.array([BX, .40])
FWD_X = 1.33                                                         # 預測 → 更新（中間往下）
FB = np.array([(BX - BW / 2, UPD_C[1]), (.10, UPD_C[1]), (.10, PRED_C[1]), (BX - BW / 2, PRED_C[1])])
R_SMALL, R_BIG = .06, .13

# ---- 右：場景（座標：英吋）
OBS0, OBS1, R_OBS = np.array([3.35, 1.00]), np.array([4.78, 1.00]), .23   # 障礙物：前一時刻、現在
E0 = np.array([3.32, .97])                                           # 前次估測
EM = np.array([4.52, .97])                                           # 預測（略落後）
ROBOT = np.array([4.05, .22])                                        # 機器人（光達在上面）
_a0 = np.arctan2(*(ROBOT - OBS1)[::-1])
ANG = _a0 + np.deg2rad(np.linspace(-45, 45, 5))
LASER = OBS1 + R_OBS * np.c_[np.cos(ANG), np.sin(ANG)]              # 表面點：面向機器人的回波
Y = LASER.mean(axis=0)                                               # 群集中心 y_g
K = .65
EP = EM + K * (Y - EM)
SR_PREV, SR_PRED, SR_UPD = .09, .30, .13
CAPTION = {"pred": "1　預測：往前推一步，圈變大",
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
    st = dict(tok=None, r=R_SMALL, hp=False, hu=False, meas_in=-1.0,
              obs=OBS1, est=EP, er=SR_UPD, vec=1.0, laser=len(LASER), meas=True, ghost=True, resid=True, cap=None)
    if ph == "final":
        return st
    st.update(ghost=False, resid=False, cap="pred")
    top_out, bot_in = np.array([FWD_X, PRED_C[1] - BH / 2]), np.array([FWD_X, UPD_C[1] + BH / 2])
    if ph == "start":
        st.update(tok=FB[-1], obs=OBS0, est=E0, er=SR_PREV, vec=0.0, laser=0, meas=False)
    elif ph == "p1":
        st.update(tok=FB[-1], r=lerp(R_SMALL, R_BIG, s), hp=True, obs=lerp(OBS0, OBS1, s),
                  est=lerp(E0, EM, s), er=lerp(SR_PREV, SR_PRED, s), vec=s, laser=0, meas=False)
    elif ph == "p2":
        st.update(tok=lerp(top_out, bot_in, s), r=R_BIG, est=EM, er=SR_PRED, laser=0, meas=False)
    elif ph == "p3":
        st.update(tok=bot_in, r=R_BIG, est=EM, er=SR_PRED, laser=int(round(min(1, 1.6 * s) * len(LASER))),
                  meas=s > .55, meas_in=max(0.0, (s - .55) / .45), cap="meas")
    elif ph == "p4":
        st.update(tok=bot_in, r=lerp(R_BIG, R_SMALL, s), hu=True, est=lerp(EM, EP, s),
                  er=lerp(SR_PRED, SR_UPD, s), ghost=True, resid=True, cap="upd")
    elif ph == "p5":
        st.update(tok=along(FB, s), ghost=True, resid=True, cap="fb")
    elif ph == "end":
        st.update(tok=FB[-1], ghost=True, resid=True, cap="fb")
    return st


def figure(key):
    ph, s = key
    st = state(ph, s)
    final = ph == "final"
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set(xlim=(0, W), ylim=(0, H), aspect="equal"); ax.axis("off")

    # ---------- 左：直式卡爾曼循環
    r1 = box(ax, *PRED_C, BW, BH, "\n" + r"$\hat{x}_g^{-}=F_g\hat{x}^{+}_{g,\rm prev}$" + "\n" +
             r"$P_g^{-}=F_gP^{+}_{g,\rm prev}F_g^{\mathsf{T}}+Q_g$", 9.5)
    txt(ax, PRED_C[0], PRED_C[1] + .19, "狀態預測", 10, chinese=True)
    r2 = box(ax, *UPD_C, BW, BH, "\n" + r"$r_g=y_g-H_g\hat{x}_g^{-}$" + "\n" + r"$\hat{x}_g^{+}=\hat{x}_g^{-}+K_gr_g$", 9.5)
    txt(ax, UPD_C[0], UPD_C[1] + .19, "量測更新", 10, chinese=True)
    for r, on in ((r1, st["hp"]), (r2, st["hu"])):
        if on:
            r.set_facecolor(LAV); r.set_edgecolor(PURPLE); r.set_linewidth(1.3)
    arw(ax, (FWD_X, PRED_C[1] - BH / 2), (FWD_X, UPD_C[1] + BH / 2))
    txt(ax, FWD_X + .08, .88, r"$\hat{x}_g^{-},P_g^{-}$", 10, ha="left")
    path(ax, FB[:3])
    arw(ax, FB[2], FB[3])
    txt(ax, .17, .88, r"$\hat{x}_g^{+},P_g^{+}$", 10, ha="left")
    # 量測 y_g 由場景接入更新方塊
    m0, m1 = np.array([2.88, UPD_C[1]]), np.array([BX + BW / 2, UPD_C[1]])
    arw(ax, m0, m1)
    txt(ax, (m0[0] + m1[0]) / 2, UPD_C[1] + .11, r"$y_g$", 10)
    if st["meas_in"] >= 0:
        q = lerp(m0, m1, st["meas_in"])
        ax.plot(*q, "x", ms=5.5, mew=1.6, color=ACC, zorder=14)
    if st["tok"] is not None:
        x, y = st["tok"]; r = st["r"]
        ax.add_patch(Circle((x, y), r, fc=PURPLE, alpha=.16, ec="none", zorder=12))
        ax.add_patch(Circle((x, y), r, fc="none", ec=PURPLE, lw=1.0, ls=(0, (3, 1.6)), zorder=13))
        ax.plot(x, y, "o", ms=3.6, color=PURPLE, zorder=14)

    # ---------- 右：場景
    ax.plot([2.95, 2.95], [.05, 1.70], color="#d8d4de", lw=.8)
    if not final and st["cap"]:
        txt(ax, 3.03, 1.62, CAPTION[st["cap"]], 9.5, fontproperties=FP, color=PURPLE, ha="left")
    # 機器人（底盤＋車頭方向＋光達）
    ax.add_patch(Circle(tuple(ROBOT), .15, fc="white", ec=INK, lw=1.0, zorder=6))
    head = (OBS1 - ROBOT) / np.linalg.norm(OBS1 - ROBOT)
    arw(ax, ROBOT - .06 * head, ROBOT + .11 * head, INK, .8, 6, 7)
    txt(ax, ROBOT[0] - .20, ROBOT[1], "機器人", 9.5, fontproperties=FP, ha="right")
    # 障礙物：前一時刻（虛線）、現在
    if np.linalg.norm(np.asarray(st["obs"]) - OBS0) > .02:
        ax.add_patch(Circle(tuple(OBS0), R_OBS, fc="none", ec=GRAY, lw=.8, ls=(0, (3, 2)), zorder=1))
        txt(ax, OBS0[0], OBS0[1] - .36, "前一時刻", 9, fontproperties=FP, color=GRAY)
    ax.add_patch(Circle(tuple(st["obs"]), R_OBS, fc=OBJ, ec=GRAY, lw=.9, zorder=2))
    txt(ax, st["obs"][0], st["obs"][1] + .36, "動態障礙物", 9.5, fontproperties=FP)
    # 前次估測、v̂Δτ
    ax.add_patch(Circle(tuple(E0), SR_PREV, fc="none", ec=GRAY, lw=.8, ls=(0, (2, 1.5)), zorder=3))
    ax.plot(*E0, "o", ms=3.2, mfc="white", mec=GRAY, mew=.9, zorder=4)
    if st["vec"] > .02:
        tip = lerp(E0, EM, st["vec"])
        arw(ax, E0 + [SR_PREV + .02, 0], tip - [.03, 0], GRAY, .8, 7, 5)
        if st["vec"] > .6:
            txt(ax, (E0[0] + EM[0]) / 2 - .05, E0[1] + .12, r"$\hat v_g\Delta\tau$", 9.5, color=GRAY)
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
        txt(ax, EM[0] - .30, EM[1] + .36, r"$\hat{x}_g^{-}$", 10, color=GRAY)
        txt(ax, 5.17, .56, "表面點", 9, fontproperties=FP, color=ACC, ha="left")
        txt(ax, 5.17, .36, r"中心 $y_g$", 9, fontproperties=FP, color=ACC, ha="left")
        txt(ax, 5.17, .80, r"更新 $\hat{x}_g^{+}$", 9, fontproperties=FP, color=PURPLE, ha="left")
        ax.plot([5.14, LASER[-1][0] + .03], [.56, LASER[-1][1]], color=ACC, lw=.5)
        ax.plot([5.14, Y[0] + .05], [.36, Y[1] - .02], color=ACC, lw=.5)
        ax.plot([5.14, EP[0] + SR_UPD * .8], [.80, EP[1]], color=PURPLE, lw=.5)
    return fig


def main():
    seq = [("final", 0.0)] * A.frames(2.4) + [("start", 0.0)] * A.frames(0.5)
    for ph, dur in [("p1", 1.4), ("p2", 0.8), ("p3", 1.4), ("p4", 1.4), ("p5", 1.6)]:
        seq += [(ph, round(v, 4)) for v in A.ramp(dur)]
    seq += [("end", 1.0)] * A.frames(0.6)
    A.build(HERE, "左_障礙追蹤卡爾曼循環_場景圖解_動畫", figure, seq)


if __name__ == "__main__":
    main()
