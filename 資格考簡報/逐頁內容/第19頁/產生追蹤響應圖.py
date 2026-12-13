#!/usr/bin/env python3
"""第 19 頁右圖：單軸設定點追蹤的時間響應（依論文一階模型計算的示意，非量測資料）。
參數依論文：追蹤係數 α = 0.09501（第四章辨識之共用值）、取樣週期 Δt_p = 0.01 s（模擬中與物理步長相同）、控制週期 Δt = 0.05 s（m = 5）；偏置設為 0。
上：設定點變化率命令 u_a（每個控制週期內保持固定）；下：設定點 s_a（每取樣步積分）與實際位置 q_a（每取樣步縮小差距 α 比例）。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["axes.unicode_minus"] = False

INK, PURPLE, LAV, GRAY, ACC = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684"
ALPHA, DTP, M = 0.09501, 0.01, 5
u_cycles = [0.30, 0.50, 0.60, 0.60, 0.45, 0.25, 0, 0, 0, 0, 0, 0, 0]   # 每個控制週期的命令（rad/s）
N = len(u_cycles) * M

u = np.repeat(u_cycles, M)                       # 取樣步上的命令（週期內保持）
s = np.zeros(N + 1); q = np.zeros(N + 1)
for n in range(N):
    q[n + 1] = (1 - ALPHA) * q[n] + ALPHA * s[n]
    s[n + 1] = s[n] + DTP * u[n]
t = np.arange(N + 1) * DTP
t_stop = 6 * M * DTP

fig, (a1, a2) = plt.subplots(2, 1, figsize=(4.6, 2.95), dpi=300, sharex=True,
                             gridspec_kw=dict(height_ratios=[1, 2.3], hspace=0.12))
fig.subplots_adjust(left=0.145, right=0.985, top=0.97, bottom=0.155)
for ax in (a1, a2):
    for k in range(0, len(u_cycles), 2):          # 控制週期交錯底色
        ax.axvspan(k * M * DTP, (k + 1) * M * DTP, color=LAV, lw=0, zorder=0)
    ax.axvline(t_stop, color=ACC, lw=1.0, ls=(0, (3, 2)), zorder=1)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.spines["left"].set_color(GRAY); ax.spines["bottom"].set_color(GRAY)
    ax.tick_params(colors=INK, labelsize=9, length=2.5)
    for lb in ax.get_xticklabels() + ax.get_yticklabels():
        lb.set_fontfamily("STIXGeneral")

# 上：命令
a1.step(np.r_[t[:-1], t[-1]], np.r_[u, u[-1]], where="post", color=PURPLE, lw=1.6)
a1.set_ylabel(r"$u_a$ (rad/s)", fontsize=9.5, color=INK)
a1.set_ylim(-0.05, 0.78); a1.set_yticks([0, 0.3, 0.6])
a1.text(t_stop + 0.008, 0.58, r"命令停止（$u_a=0$）", fontsize=9.5, color=ACC, va="center")
y0 = 0.22                                        # 控制週期標註放在命令為 0 的區段
a1.annotate("", xy=(0.35, y0), xytext=(0.40, y0),
            arrowprops=dict(arrowstyle="<->", lw=0.9, color=INK, shrinkA=0, shrinkB=0))
a1.text(0.405, y0, r"控制週期（5 個取樣步）", fontsize=9, color=INK, va="center")

# 下：設定點與實際位置
a2.step(t, s, where="post", color=GRAY, lw=1.3, label=r"設定點 $s_a$（每取樣步積分）")
a2.plot(t, q, color=PURPLE, lw=1.7, label=r"實際位置 $q_a$", zorder=3)
a2.plot(t[::1], q[::1], "o", ms=1.9, color=PURPLE, zorder=4)
a2.set_ylabel("關節角 (rad)", fontsize=9.5, color=INK)
a2.set_xlabel("時間 (s)", fontsize=9.5, color=INK)
a2.set_xlim(0, N * DTP); a2.set_ylim(-0.005, 0.175)
a2.legend(loc="lower right", fontsize=9, frameon=False, handlelength=2.2)

# 追蹤落後 ε = s − q（取命令停止時刻）
n_s = int(round(t_stop / DTP))
a2.annotate("", xy=(t_stop - 0.004, q[n_s]), xytext=(t_stop - 0.004, s[n_s]),
            arrowprops=dict(arrowstyle="<->", lw=0.9, color=INK, shrinkA=0, shrinkB=0))
a2.text(t_stop + 0.007, (q[n_s] + s[n_s]) / 2 + 0.002, r"$\epsilon$", fontsize=12, color=INK, ha="left", va="center")
# 命令停止後仍追蹤
n_a = n_s + 9
a2.annotate("命令停止後，關節\n仍持續追向設定點", xy=(t[n_a], q[n_a]), xytext=(0.43, 0.075), fontsize=9.5,
            color=ACC, ha="left", va="center",
            arrowprops=dict(arrowstyle="-|>", lw=0.9, color=ACC, shrinkA=2, shrinkB=3, mutation_scale=8))

out = HERE / "右_設定點追蹤響應.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out, f"命令停止時落後 {s[n_s]-q[n_s]:.4f} rad；停止後 0.30 s 剩 {s[-1]-q[-1]:.4f} rad")
