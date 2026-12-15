#!/usr/bin/env python3
"""第 6 頁圖解（12/15 Howard：「第六頁希望可以搭配圖解」）：把上方段落的因果畫成一條三格橫向圖解。

① MPC 預測：假設命令立即成為運動（直接積分）；
② 實際執行：底盤速度命令經命令平滑、雷射防護、輪級限制修正；手臂設定點變化率先積分成設定點，再由關節追蹤（有落後）；
   另有已送出、尚未生效的在途命令；
③ 預測與實際的差異：同一段命令下，直接積分的預測（虛線）與實際關節位置（實線）之間的落差。
   ③ 的曲線依論文一階設定點追蹤模型計算（α = 0.09501、取樣週期 0.01 s、控制週期 5 個取樣步，
   在途命令延後一個控制週期生效），為示意，非量測資料。
配色同第 14 頁流程圖（紫 #5b3a9b 框線、淺紫 #ede7f6 底），字型標楷體／數學 STIX。
尺寸 12.3 × 1.45 in（放在投影片標題下、兩張圖上方，約取代原段落位置）。
用法：/usr/bin/python3 產生圖解.py
輸出：上_命令執行差異圖解.png
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Circle

HERE = Path(__file__).resolve().parent
FONT = HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(str(FONT))
plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(FONT)).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
INK, SUB, PURPLE, LAV, BLUE, GRAY = "#1f1530", "#4a3b66", "#5b3a9b", "#ede7f6", "#1f5fbf", "#8a8494"

# ③ 的曲線：命令 0.6 rad/s 持續 0.25 s 後停止
ALPHA, DTP, M = 0.09501, 0.01, 5
N = 60
u = np.where(np.arange(N) < 25, 0.6, 0.0)
u_eff = np.r_[np.zeros(M), u[:-M]]                                   # 在途命令：延後一個控制週期生效
s = np.zeros(N + 1); q = np.zeros(N + 1); pred = np.zeros(N + 1)
for n in range(N):
    pred[n + 1] = pred[n] + DTP * u[n]                               # 直接積分：命令立即成為運動
    s[n + 1] = s[n] + DTP * u_eff[n]
    q[n + 1] = (1 - ALPHA) * q[n] + ALPHA * s[n]
t = np.arange(N + 1) * DTP

W, H = 12.3, 1.45
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1]); ax.set(xlim=(0, W), ylim=(0, H)); ax.axis("off")


def box(x0, w, title, k):
    ax.add_patch(FancyBboxPatch((x0, .06), w, 1.22, boxstyle="round,pad=0,rounding_size=.06",
                                fc=LAV, ec=PURPLE, lw=1.5))
    ax.add_patch(Circle((x0 + .02, 1.26), .14, fc=PURPLE, ec="white", lw=1.2, zorder=3))
    ax.text(x0 + .02, 1.255, str(k), ha="center", va="center", fontsize=10.5, color="white", zorder=4)
    ax.text(x0 + w / 2, 1.08, title, ha="center", va="center", fontsize=13, color=INK)


def arrow(x0, x1, y=.72):
    ax.add_patch(FancyArrowPatch((x0, y), (x1, y), arrowstyle="-|>", mutation_scale=14, lw=1.6, color=PURPLE))


# ① MPC 預測
x1, w1 = .15, 2.85
box(x1, w1, "MPC 預測", 1)
ax.text(x1 + w1 / 2, .74, "依模型往前推未來運動", ha="center", va="center", fontsize=12, color=SUB)
ax.text(x1 + w1 / 2, .40, "假設命令【立即】變成運動", ha="center", va="center", fontsize=12, color=INK)
arrow(x1 + w1 + .04, x1 + w1 + .36)

# ② 實際執行
x2, w2 = x1 + w1 + .40, 5.10
box(x2, w2, "實際執行：命令介面不同", 2)
rows = [("底盤", "速度命令 → 命令平滑 → 雷射防護 → 輪級限制（被修正）"),
        ("手臂", "設定點變化率 → 積分成設定點 → 關節追蹤（有落後）")]
for i, (who, chain) in enumerate(rows):
    y = .76 - i * .31
    ax.text(x2 + .18, y, who, ha="left", va="center", fontsize=12, color=PURPLE, fontweight="bold")
    ax.text(x2 + .72, y, chain, ha="left", va="center", fontsize=11.5, color=INK)
ax.text(x2 + w2 / 2, .18, "另有已送出、尚未生效的【在途命令】", ha="center", va="center", fontsize=11.5, color=BLUE)
arrow(x2 + w2 + .04, x2 + w2 + .36)

# ③ 預測與實際的差異（小圖）
x3 = x2 + w2 + .40; w3 = W - .15 - x3
box(x3, w3, "預測與實際產生差異", 3)
pa = fig.add_axes([(x3 + .30) / W, .12, (w3 - .45) / W, .55])
pa.fill_between(t, q, pred, color=PURPLE, alpha=.13, lw=0)
pa.plot(t, pred, color=GRAY, lw=1.4, ls=(0, (4, 2)))
pa.plot(t, q, color=PURPLE, lw=1.8)
k = 30
pa.annotate("", xy=(t[k], q[k]), xytext=(t[k], pred[k]),
            arrowprops=dict(arrowstyle="<->", lw=.9, color=INK, shrinkA=0, shrinkB=0))
mid = (q[k] + pred[k]) / 2                                           # 標籤放右下空白處，細線指到誤差箭頭
pa.plot([t[k] + .004, .43], [mid, .06], color=INK, lw=.6)
pa.text(.44, .05, "誤差", fontsize=11, color=INK, ha="left", va="center")
pa.text(.60, pred[-1] + .004, "預測", fontsize=11, color=GRAY, ha="right", va="bottom")
pa.text(.60, q[-1] - .012, "實際", fontsize=11, color=PURPLE, ha="right", va="top")
pa.set(xlim=(0, .6), ylim=(-.01, .19), xticks=[], yticks=[])
for sp in ("top", "right"):
    pa.spines[sp].set_visible(False)
pa.spines["left"].set_color(GRAY); pa.spines["bottom"].set_color(GRAY)
pa.patch.set_alpha(0)

# 【】→ 藍字：重畫藍色片段（文字中【】為標記，畫的時候去掉並上色）
for txt in list(ax.texts):
    sraw = txt.get_text()
    if "【" in sraw:
        x, y = txt.get_position()
        ha = txt.get_ha(); fs = txt.get_fontsize()
        txt.remove()
        parts = [p for seg in sraw.split("【") for p in seg.split("】")]
        colors = [INK if i % 2 == 0 else BLUE for i in range(len(parts))]
        if "在途" in sraw:
            colors = [BLUE] * len(parts)
        fig.canvas.draw(); rd = fig.canvas.get_renderer()
        widths = []
        for p in parts:
            tt = ax.text(0, 0, p, fontsize=fs); widths.append(tt.get_window_extent(rd).width); tt.remove()
        tot = sum(widths) / fig.dpi * (W / fig.get_size_inches()[0])
        xs = x - tot / 2 if ha == "center" else x
        for p, c, wpx in zip(parts, colors, widths):
            ax.text(xs, y, p, fontsize=fs, color=c, ha="left", va="center")
            xs += wpx / fig.dpi

out = HERE / "上_命令執行差異圖解.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out, f"0.30 s 時 預測 {pred[30]:.3f}、實際 {q[30]:.3f} rad")
