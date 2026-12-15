#!/usr/bin/env python3
"""第 19 頁右圖（設定點追蹤響應）的動畫版：時間游標由左往右掃，曲線跟著畫出。

模型與參數同 產生追蹤響應圖.py（α = 0.09501、Δt_p = 0.01 s、m = 5，依論文一階模型計算，非量測資料）。
動畫：命令 u_a、設定點 s_a（每取樣步積分一階）、實際位置 q_a 隨游標同步畫出；
游標經過 0.30 s 時出現「命令停止」虛線與落後量 ε，之後 q_a 繼續追向設定點，再出現說明箭頭。
游標掃完 0.65 s 的畫面＝原圖。播放順序：終點畫面（第一格）→ 回到 0 s → 掃描（實際時間放慢約 7 倍）→ 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：右_設定點追蹤響應_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import 動畫共用 as A                                                 # noqa: E402

FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["axes.unicode_minus"] = False

INK, PURPLE, LAV, GRAY, ACC = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684"
ALPHA, DTP, M = 0.09501, 0.01, 5
u_cycles = [0.30, 0.50, 0.60, 0.60, 0.45, 0.25, 0, 0, 0, 0, 0, 0, 0]
N = len(u_cycles) * M
u = np.repeat(u_cycles, M)
s = np.zeros(N + 1); q = np.zeros(N + 1)
for n in range(N):
    q[n + 1] = (1 - ALPHA) * q[n] + ALPHA * s[n]
    s[n + 1] = s[n] + DTP * u[n]
t = np.arange(N + 1) * DTP
t_stop = 6 * M * DTP
T_END = N * DTP
n_s = int(round(t_stop / DTP))
n_a = n_s + 9


def figure(tc):
    """tc：游標時間（s）；tc ≥ T_END 為完整原圖。"""
    full = tc >= T_END - 1e-9
    k = N if full else int(np.floor(tc / DTP + 1e-9))     # 已走過的取樣步
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(4.6, 2.95), dpi=300, sharex=True,
                                 gridspec_kw=dict(height_ratios=[1, 2.3], hspace=0.12))
    fig.subplots_adjust(left=0.145, right=0.985, top=0.97, bottom=0.155)
    for ax in (a1, a2):
        for kk in range(0, len(u_cycles), 2):
            ax.axvspan(kk * M * DTP, (kk + 1) * M * DTP, color=LAV, lw=0, zorder=0)
        if tc >= t_stop:
            ax.axvline(t_stop, color=ACC, lw=1.0, ls=(0, (3, 2)), zorder=1)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.spines["left"].set_color(GRAY); ax.spines["bottom"].set_color(GRAY)
        ax.tick_params(colors=INK, labelsize=9, length=2.5)
        for lb in ax.get_xticklabels() + ax.get_yticklabels():
            lb.set_fontfamily("STIXGeneral")

    # 上：命令（畫到游標）
    if full:
        a1.step(np.r_[t[:-1], t[-1]], np.r_[u, u[-1]], where="post", color=PURPLE, lw=1.6)
    elif k > 0:
        tt = np.r_[t[:k], tc]
        a1.step(tt, np.r_[u[:k], u[k - 1]], where="post", color=PURPLE, lw=1.6)
    a1.set_ylabel(r"$u_a$ (rad/s)", fontsize=9.5, color=INK)
    a1.set_ylim(-0.05, 0.78); a1.set_yticks([0, 0.3, 0.6])
    if tc >= t_stop:
        a1.text(t_stop + 0.008, 0.58, r"命令停止（$u_a=0$）", fontsize=9.5, color=ACC, va="center")
    y0 = 0.22
    a1.annotate("", xy=(0.35, y0), xytext=(0.40, y0),
                arrowprops=dict(arrowstyle="<->", lw=0.9, color=INK, shrinkA=0, shrinkB=0))
    a1.text(0.405, y0, r"控制週期（5 個取樣步）", fontsize=9, color=INK, va="center")

    # 下：設定點與實際位置（畫到游標）
    kk = N if full else k
    a2.step(t[:kk + 1], s[:kk + 1], where="post", color=GRAY, lw=1.3, label=r"設定點 $s_a$（每取樣步積分）")
    a2.plot(t[:kk + 1], q[:kk + 1], color=PURPLE, lw=1.7, label=r"實際位置 $q_a$", zorder=3)
    a2.plot(t[:kk + 1], q[:kk + 1], "o", ms=1.9, color=PURPLE, zorder=4)
    a2.set_ylabel("關節角 (rad)", fontsize=9.5, color=INK)
    a2.set_xlabel("時間 (s)", fontsize=9.5, color=INK)
    a2.set_xlim(0, T_END); a2.set_ylim(-0.005, 0.175)
    a2.legend(loc="lower right", fontsize=9, frameon=False, handlelength=2.2)

    if tc >= t_stop:
        a2.annotate("", xy=(t_stop - 0.004, q[n_s]), xytext=(t_stop - 0.004, s[n_s]),
                    arrowprops=dict(arrowstyle="<->", lw=0.9, color=INK, shrinkA=0, shrinkB=0))
        a2.text(t_stop + 0.007, (q[n_s] + s[n_s]) / 2 + 0.002, r"$\epsilon$", fontsize=12, color=INK,
                ha="left", va="center")
    if tc >= t[n_a] + 0.03:
        a2.annotate("命令停止後，關節\n仍持續追向設定點", xy=(t[n_a], q[n_a]), xytext=(0.43, 0.075), fontsize=9.5,
                    color=ACC, ha="left", va="center",
                    arrowprops=dict(arrowstyle="-|>", lw=0.9, color=ACC, shrinkA=2, shrinkB=3, mutation_scale=8))
    if not full:                                          # 游標與目前的兩個點
        for ax in (a1, a2):
            ax.axvline(tc, color=INK, lw=0.7, alpha=.55, zorder=6)
        a2.plot(t[k], s[k], "s", ms=3.6, mfc="white", mec=GRAY, mew=1.0, zorder=7)
        a2.plot(t[k], q[k], "o", ms=4.4, mfc=PURPLE, mec="white", mew=.7, zorder=8)
    return fig


def main():
    seq = [T_END] * A.frames(2.0) + [0.0] * A.frames(0.5)
    seq += [round(v, 4) for v in A.ramp(4.6, 0.0, T_END, ease=False)]
    A.build(HERE, "右_設定點追蹤響應_動畫", figure, seq)


if __name__ == "__main__":
    main()
