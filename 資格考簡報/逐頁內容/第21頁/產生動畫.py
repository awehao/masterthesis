#!/usr/bin/env python3
"""第 21 頁左圖（論文圖 3.3 障礙追蹤卡爾曼循環）的動畫版＋場景圖解。

上半：論文圖 3.3 循環（畫法沿用 build_condensed_figures.py 的 kalman_cycle，版面不變），
      一個「估測點＋不確定圈」走一輪（圈大小示意 P 的大小，不是實際數值）。
下半：場景圖解（12/15 Howard：「21 頁動畫更新希望搭配圖解」），與上半同步：
  1 預測：狀態預測方塊亮起時，估測點依估測速度往前推一步（v̂Δτ），不確定圈變大（P⁻）；
  2 量測：量測進來時，雷射打到障礙物朝感測器的表面，分群後取中心 y_g（×）；
  3 更新：量測更新方塊亮起時，估測點被拉向量測（殘差 r_g × 增益 K_g），圈縮小（P⁺）；
  4 回授：更新結果成為下一次預測的起點。
  幾何、增益（0.65）與圈大小皆為示意；光達在障礙物左下方，雷射只打到面向光達的表面，
  群集中心因此落在可見表面、偏向光達，會偏離真正中心（論文 3.4.1 節所說的中心滑移）。
終點畫面（第一格）：上半＝原圖，下半＝完整圖解（前次估測、預測、量測、更新與圖例）。
播放順序：終點畫面 → 起點 → 一輪 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_障礙追蹤卡爾曼循環_動畫.gif／.mp4／_第一格.png（5.8 × 2.95 in；投影片寬 6.25 in 時高 3.18 in）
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
FIG_H, LOOP_H = 2.95, 1.75
SCENE_YMAX = 10 * (FIG_H - LOOP_H) / 5.8                             # 場景圖等比例（x 0–10）
R_SMALL, R_BIG = .12, .25
FEED = np.array([(7.55, .925), (7.55, .38), (2.30, .38), (2.30, .925)])

# 場景幾何（示意）
# 12/15 Howard「依圖解，預測出的動態障礙物位置差好多」⇒ 前次估測貼著障礙物前一時刻位置，
# 預測只略落後於現在位置（一步 Δτ 很短，示意時把一步的位移放大以便看見）
OBS0, OBS1, R_OBS = np.array([1.90, .95]), np.array([4.20, .95]), .40   # 障礙物：前一時刻、現在
E0 = np.array([1.85, .90])                                           # 前次估測 x̂⁺_prev（貼近前一時刻位置）
EM = np.array([3.75, .90])                                           # 預測 x̂⁻ = x̂⁺_prev + v̂Δτ（略落後）
SENSOR = np.array([3.50, .16])                                        # 機器人上的光達（在障礙物左下方）
_a0 = np.arctan2(*(SENSOR - OBS1)[::-1])                             # 障礙物中心看向光達的方向
ANG = _a0 + np.deg2rad(np.linspace(-45, 45, 5))
LASER = OBS1 + R_OBS * np.c_[np.cos(ANG), np.sin(ANG)]              # 雷射只打得到面向光達的表面
Y = LASER.mean(axis=0)                                               # 群集中心量測 y_g
K = .65
EP = EM + K * (Y - EM)                                               # 更新 x̂⁺
SR_PREV, SR_PRED, SR_UPD = .18, .55, .25                             # 圈半徑（示意 P）
CAPTION = {"pred": "1　預測：依估測速度往前推一步，圈變大",          # 標楷體沒有圈號字，用數字
           "meas": "2　量測：雷射打到表面，分群取中心 $y_g$",
           "upd": "3　更新：拉向量測（$r_g$ 乘 $K_g$），圈變小",
           "fb": "4　更新結果是下一次預測的起點"}


def along(pts, u):
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = u * seg.sum()
    for (p, q), L in zip(zip(pts[:-1], pts[1:]), seg):
        if s <= L:
            return p + (q - p) * (s / L)
        s -= L
    return pts[-1]


def lerp(a, b, s):
    return np.asarray(a) + (np.asarray(b) - np.asarray(a)) * s


def state(ph, s):
    """(階段, 進度) → 上半 token、下半場景。"""
    st = dict(tok=None, r=R_SMALL, hp=False, hu=False, my=-1.0,
              obs=OBS1, est=EP, er=SR_UPD, prev=True, vec=1.0, laser=len(LASER), meas=True,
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
        st.update(tok=(lerp(4.30, 5.40, s), 1.65), r=R_BIG, obs=OBS1,
                  est=EM, er=SR_PRED, laser=0, meas=False)
    elif ph == "p3":                                                 # 量測進入
        st.update(tok=(5.40, 1.65), r=R_BIG, my=lerp(2.72, 2.30, s), obs=OBS1,
                  est=EM, er=SR_PRED, laser=int(round(s * len(LASER))), meas=s > .7, cap="meas")
    elif ph == "p4":                                                 # 更新：圈縮小
        st.update(tok=(5.40, 1.65), r=lerp(R_BIG, R_SMALL, s), hu=True, est=lerp(EM, EP, s),
                  er=lerp(SR_PRED, SR_UPD, s), ghost=True, resid=True, cap="upd")
    elif ph == "p5":                                                 # 回授
        st.update(tok=along(FEED, s), ghost=True, resid=True, cap="fb")
    elif ph == "end":
        st.update(tok=FEED[-1], ghost=True, resid=True, cap="fb")
    return st


def loop_panel(ax, st):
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
    ax.set(xlim=(0, 10), ylim=(0, SCENE_YMAX), aspect="equal"); ax.axis("off")
    ax.plot([.05, 9.95], [SCENE_YMAX - .03] * 2, color="#d8d4de", lw=.8)
    # 障礙物（實際）
    if np.linalg.norm(np.asarray(st["obs"]) - OBS0) > .05:            # 障礙物前一時刻位置（虛線輪廓）
        ax.add_patch(Circle(tuple(OBS0), R_OBS, fc="none", ec=GRAY, lw=.9, ls=(0, (3, 2)), zorder=1))
        txt(ax, OBS0[0], OBS0[1] - .58, "前一時刻", 10, fontproperties=FP, color=GRAY)
    ax.add_patch(Circle(tuple(st["obs"]), R_OBS, fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
    txt(ax, st["obs"][0], st["obs"][1] + .60, "動態障礙物", 10.5, fontproperties=FP, color=INK)
    # 前次估測
    if st["prev"]:
        ax.add_patch(Circle(tuple(E0), SR_PREV, fc="none", ec=GRAY, lw=.9, ls=(0, (2, 1.5)), zorder=3))
        ax.plot(*E0, "o", ms=4.2, mfc="white", mec=GRAY, mew=1.0, zorder=4)
    # v̂Δτ
    if st["vec"] > .02:
        tip = lerp(E0, EM, st["vec"])
        ax.add_patch(FancyArrowPatch(tuple(E0 + [SR_PREV + .03, 0]), tuple(tip - [.05, 0]), arrowstyle="-|>",
                                     mutation_scale=8, lw=.9, color=GRAY, shrinkA=0, shrinkB=0, zorder=5))
        if st["vec"] > .6:
            txt(ax, (E0[0] + EM[0]) / 2 - .15, E0[1] + .20, r"$\hat v_g\Delta\tau$", 11, color=GRAY)
    # 預測（更新後留下灰色虛線圈）
    if st["ghost"]:
        ax.add_patch(Circle(tuple(EM), SR_PRED, fc="none", ec=GRAY, lw=1.0, ls=(0, (3, 2)), zorder=3))
        ax.plot(*EM, "o", ms=4.2, color=GRAY, zorder=4)
    # 雷射回波與群集中心
    # 光達（機器人）：12/15 Howard 問「為什麼量測集中在左下」⇒ 畫出光達與雷射線
    ax.add_patch(Circle(tuple(SENSOR), .13, fc="white", ec=INK, lw=1.0, zorder=6))
    ax.plot(*SENSOR, "o", ms=2.6, color=INK, zorder=7)
    txt(ax, SENSOR[0] - .20, SENSOR[1], "光達", 10, fontproperties=FP, color=INK, ha="right")
    for p in LASER[:st["laser"]]:
        ax.plot([SENSOR[0], p[0]], [SENSOR[1], p[1]], color=ACC, lw=.5, alpha=.45, zorder=5)
    for p in LASER[:st["laser"]]:
        ax.plot(*p, marker="x", ms=3.6, mew=.9, color=ACC, zorder=6)
    if st["meas"]:
        ax.plot(*Y, marker="x", ms=8, mew=1.9, color=ACC, zorder=8)
    if st["resid"]:
        ax.add_patch(FancyArrowPatch(tuple(EM), tuple(Y), arrowstyle="-|>", mutation_scale=7, lw=.8,
                                     color=ACC, shrinkA=2, shrinkB=4, zorder=7))
    # 目前估測（紫）
    e, r = st["est"], st["er"]
    ax.add_patch(Circle(tuple(e), r, fc=PURPLE, alpha=.16, ec="none", zorder=9))
    ax.add_patch(Circle(tuple(e), r, fc="none", ec=PURPLE, lw=1.2, zorder=10))
    ax.plot(*e, "o", ms=4.6, color=PURPLE, zorder=11)
    # 圖例
    lx, ly = 6.25, [1.80, 1.45, 1.10, .75, .40]                         # 12/15 補「表面點」列：回波給 CBF、中心給卡爾曼
    ax.add_patch(Circle((lx, ly[0]), .11, fc="none", ec=GRAY, lw=.9, ls=(0, (2, 1.5))))
    ax.plot(lx, ly[0], "o", ms=3.6, mfc="white", mec=GRAY, mew=1.0)
    ax.add_patch(Circle((lx, ly[1]), .13, fc="none", ec=GRAY, lw=1.0, ls=(0, (3, 2))))
    ax.plot(lx, ly[1], "o", ms=3.6, color=GRAY)
    ax.plot(lx, ly[2], marker="x", ms=3.6, mew=.9, color=ACC)
    ax.plot(lx, ly[3], marker="x", ms=7, mew=1.7, color=ACC)
    ax.add_patch(Circle((lx, ly[4]), .13, fc=PURPLE, alpha=.16, ec="none"))
    ax.add_patch(Circle((lx, ly[4]), .13, fc="none", ec=PURPLE, lw=1.2))
    ax.plot(lx, ly[4], "o", ms=3.8, color=PURPLE)
    for y, s in zip(ly, [r"前次估測 $\hat x_{g,\rm prev}^{+}$", r"預測 $\hat x_g^{-}$，虛線圈 $P_g^{-}$",
                         r"表面點：雷射回波（給 CBF）", r"群集中心 $y_g$（給卡爾曼）",
                         r"更新 $\hat x_g^{+}$，實線圈 $P_g^{+}$"]):
        txt(ax, lx + .30, y, s, 10.5, fontproperties=FP, ha="left")
    if not final and st["cap"]:
        txt(ax, .10, SCENE_YMAX - .20, CAPTION[st["cap"]], 10.5, fontproperties=FP, color=PURPLE, ha="left")


def figure(key):
    ph, s = key
    st = state(ph, s)
    fig = plt.figure(figsize=(5.8, FIG_H))
    loop_panel(fig.add_axes([0, (FIG_H - LOOP_H) / FIG_H, 1, LOOP_H / FIG_H]), st)
    scene_panel(fig.add_axes([0, 0, 1, (FIG_H - LOOP_H) / FIG_H]), st, ph == "final")
    return fig


def main():
    seq = [("final", 0.0)] * A.frames(2.4) + [("start", 0.0)] * A.frames(0.5)
    for ph, dur in [("p1", 1.4), ("p2", 0.8), ("p3", 1.2), ("p4", 1.4), ("p5", 1.6)]:
        seq += [(ph, round(v, 4)) for v in A.ramp(dur)]
    seq += [("end", 1.0)] * A.frames(0.6)
    A.build(HERE, "左_障礙追蹤卡爾曼循環_動畫", figure, seq)


if __name__ == "__main__":
    main()
