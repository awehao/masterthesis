#!/usr/bin/env python3
"""第 22 頁左圖（論文圖 3.4 候選運動比較）的動畫版。

幾何、畫風、版面與論文圖相同（預口試論文/overleaf/figsrc/ch03/build_condensed_figures.py 的 dynamic_row）：
(a) 目前觀測維持靜止；(b)–(d) 從同一個起點、同一個時鐘播放到「同一未來時刻」，
動態障礙物依目前速度等速外推，機器人依各候選（維持速度／降低速度／側向避讓）前進。
播到終點時與論文圖完全相同，再標出 (b) 重疊、(c)(d) 間距。
(d) 側向避讓輪流播兩種：往下（從動態障礙物前方通過，論文圖）與往上（從後方繞過）。
往上不能直接鏡像往下的路徑：動態障礙物往下走，鏡像路徑在途中（s≈0.74）中心距只剩 0.34 m，會重疊；
改用 (0.4,0)→(1.0,0.75)→(1.45,0.85)，路徑長 1.42 m（往下 1.40 m，同速），全程中心距最小 0.65 m（半徑和 0.55 m）。

播放順序：往下終點（與論文圖相同，當作第一格，匯出 PDF／列印時顯示這格）→ 起點 → 往上播放 → 往上終點
→ 起點 → 往下播放 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_候選運動比較_動畫.gif（PowerPoint 換圖即可自動循環播放）、左_候選運動比較_動畫.mp4
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "slide22_anim_mpl"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Polygon
import numpy as np

HERE = Path(__file__).resolve().parent
NAME = "左_候選運動比較_動畫"
plt.rcParams.update({"font.family": "DejaVu Serif", "mathtext.fontset": "stix",
                     "savefig.facecolor": "white", "font.size": 11})
INK, GRAY, LIGHT, RED = "#161616", "#747474", "#eeeeee", "#d62728"
FPS = 25
T_HOLD_END, T_HOLD_START, T_MOVE = 2.0, 0.6, 2.4
WIDTH_PX = 1600
DPI = WIDTH_PX / 5.8

START = np.array([.4, 0.])
OLD = np.array([1.6, 1.4])
FUTURE = np.array([1.6, 0.])
# 各候選在「同一未來時刻」的位置與路徑（與論文圖相同）
PATHS = {1: [START, FUTURE], 2: [START, np.array([.78, 0.])], 3: [START, np.array([1.02, -.34]), np.array([1.6, -.72])]}
UP_PATH = [START, np.array([1.0, .75]), np.array([1.45, .85])]           # (d) 往上：從後方繞過


def arrow(ax, a, b, dashed=False, z=8):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=9, shrinkA=0, shrinkB=0,
                                 lw=.85, color=INK, ls="--" if dashed else "-", zorder=z))


def path(ax, pts, **kw):
    a = np.asarray(pts)
    opts = dict(color=INK, lw=.85, zorder=7)
    opts.update(kw)
    ax.plot(a[:, 0], a[:, 1], **opts)


def robot(ax, p, ghost=False):
    p = np.asarray(p)
    ax.add_patch(Circle(p, .30, ec=GRAY if ghost else INK, fc="white", lw=.85, ls=":" if ghost else "-",
                        zorder=4 if ghost else 6))
    if ghost:
        return
    for angle in np.arange(4) * np.pi / 2:
        n = np.array([np.cos(angle), np.sin(angle)])
        t = np.array([-n[1], n[0]])
        c = p + .245 * n
        verts = [c + i * .025 * n + j * .060 * t for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]
        ax.add_patch(Polygon(verts, ec=INK, fc=LIGHT, lw=.5, zorder=7))
    arrow(ax, p + [-.1, 0], p + [.12, 0])


def pedestrian(ax, p):
    x, y = p
    ax.add_patch(Circle((x, y), .25, ec=GRAY, fc=LIGHT, lw=.8, zorder=8))
    ax.add_patch(Circle((x, y + .10), .065, ec=INK, fc=INK, zorder=9))
    path(ax, [(x, y + .02), (x, y - .075)], lw=2, zorder=9)
    path(ax, [(x - .095, y - .01), (x + .095, y - .01)], lw=1.4, zorder=9)
    path(ax, [(x - .07, y - .17), (x, y - .075), (x + .07, y - .17)], lw=1.1, zorder=9)


def along(pts, s):
    """折線上依弧長比例 s∈[0,1] 的位置與走過的部分（等速）。"""
    pts = [np.asarray(p, float) for p in pts]
    seg = [np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])]
    target, done = s * sum(seg), [pts[0]]
    for (a, b), L in zip(zip(pts, pts[1:]), seg):
        if target <= L:
            q = a + (b - a) * (target / L if L else 0)
            return q, done + [q]
        target -= L
        done.append(b)
    return pts[-1], done


def frame(s, marks, out, up=False):
    fig = plt.figure(figsize=(5.8, 1.65))
    for i in range(4):
        ax = fig.add_axes([.008 + i * .25, .10, .236, .88])
        ax.set_aspect("equal")
        ax.set(xlim=(-.02, 2.10), ylim=(-1.14, 1.78))
        ax.axis("off")
        path(ax, [(-.02, 0), (2.10, 0)], color="#bbbbbb", ls=":", lw=.6, zorder=1)
        if i == 0:
            robot(ax, START)
            pedestrian(ax, OLD)
            arrow(ax, (.80, 0), (1.28, 0))
            arrow(ax, (1.6, 1.01), (1.6, .58))
        else:
            robot(ax, START, ghost=True)
            path(ax, [OLD, FUTURE], color=GRAY, ls=":", lw=.7, zorder=2)
            arrow(ax, (1.6, 1.16), (1.6, .36), dashed=True, z=3)
            pos, trail = along(UP_PATH if (i == 3 and up) else PATHS[i], s)
            if len(trail) > 1 and s > 0:
                path(ax, trail, lw=1.0, zorder=3)
            robot(ax, pos)
            ped = OLD + s * (FUTURE - OLD)
            pedestrian(ax, ped)
            if marks:
                if i == 1:      # 維持原速度：同一時刻重疊
                    ax.add_patch(Circle(FUTURE, .40, ec=RED, fc="none", lw=1.6, zorder=13))
                else:           # 降低速度／側向避讓：仍有間距
                    v = FUTURE - pos
                    v /= np.linalg.norm(v)
                    ax.add_patch(FancyArrowPatch(pos + .30 * v, FUTURE - .25 * v, arrowstyle="<->",
                                                 mutation_scale=6, color=INK, lw=.7, zorder=12))
        fig.text(.125 + i * .25, .055, f"({chr(97 + i)})", fontsize=11, ha="center", va="center")
    fig.savefig(out, dpi=DPI)
    plt.close(fig)


def main():
    tmp = Path(tempfile.mkdtemp(prefix="slide22_frames_"))
    move = lambda up: [(k / (round(T_MOVE * FPS) - 1), False, up) for k in range(round(T_MOVE * FPS))]
    hold = lambda s, m, up, sec: [(s, m, up)] * round(sec * FPS)
    seq = (hold(1.0, True, False, T_HOLD_END) + hold(0.0, False, True, T_HOLD_START) + move(True)
           + hold(1.0, True, True, T_HOLD_END) + hold(0.0, False, False, T_HOLD_START) + move(False))
    cache = {}
    for n, (s, m, up) in enumerate(seq):
        key = (round(s, 6), m, up)
        dst = tmp / f"f{n:04d}.png"
        if key in cache:
            shutil.copyfile(cache[key], dst)
        else:
            frame(s, m, dst, up)
            cache[key] = dst
    gif, mp4 = HERE / f"{NAME}.gif", HERE / f"{NAME}.mp4"
    src = ["-framerate", str(FPS), "-i", str(tmp / "f%04d.png")]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf",
                    "split[a][b];[a]palettegen=max_colors=64:stats_mode=full[p];[b][p]paletteuse=dither=none",
                    "-loop", "0", str(gif)], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2:color=white",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", "-movflags", "+faststart", str(mp4)],
                   check=True)
    shutil.copyfile(tmp / "f0000.png", HERE / f"{NAME}_第一格.png")
    shutil.rmtree(tmp)
    print(gif, gif.stat().st_size, mp4, mp4.stat().st_size, len(seq) / FPS, "s")


if __name__ == "__main__":
    main()
