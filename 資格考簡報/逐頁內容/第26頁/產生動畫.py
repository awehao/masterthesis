#!/usr/bin/env python3
"""第 26 頁左圖（論文圖 3.8 門扇與抽屜操作俯視示意）的動畫版。

直接匯入論文圖的繪圖程式（預口試論文/overleaf/figsrc/ch03/build_mechanism_topview.py）的幾何與畫風：
(a) 門扇：門角 0°→85°，底盤位姿依論文圖所用住宅任務記錄的路徑（以門角內插），
    門角隨時間的變化也取自同一筆記錄（每 0.5 s 一點、共 9 s），以 2 倍速播放；
(b) 抽屜：開度 0→0.20 m，底盤在記錄的抓持位與拉開後位姿之間內插（該記錄只有起訖兩點，時間曲線為平滑示意）。
手臂維持論文圖的兩段示意畫法，末端固定在把手上（固定抓持）。
移動中只畫幾何，隨物件移動的標註（門扇(φ)、p_H(φ)、φ−φ0、λ、底盤路徑等）在終點畫面出現；
終點畫面與論文圖相同。

播放順序：終點畫面（第一格，匯出 PDF／列印時顯示）→ 回到起點 → 播放 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_門扇與抽屜操作俯視_動畫.gif（PowerPoint 換圖即可自動循環播放）、左_門扇與抽屜操作俯視_動畫.mp4
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG))
import numpy as np                                                   # noqa: E402
from scipy.interpolate import PchipInterpolator                      # noqa: E402
from matplotlib.patches import Arc, Circle, Polygon, Rectangle       # noqa: E402
import build_mechanism_topview as M                                  # noqa: E402
from method_diagrams import FONT, INK, GRAY, LIGHT, arrow, line, plt, robot_plan, text   # noqa: E402

NAME = "左_門扇與抽屜操作俯視_動畫"
FPS = 25
T_HOLD_END, T_HOLD_START = 2.0, 0.6
SPEEDUP = 2.0
P = np.array(M.DOOR_PATH)                                            # x, y, yaw_deg, door_deg
T_REC = np.arange(len(P)) * 0.5                                      # 記錄每 0.5 s 一點
T_MOVE = T_REC[-1] / SPEEDUP
door_of_t = PchipInterpolator(T_REC, P[:, 3])                        # 記錄的門角時間曲線（單調、平滑）
WIDTH_PX = 1500


def door_state(deg):
    return np.array([np.interp(deg, P[:, 3], P[:, k]) for k in range(3)])


def door_panel(ax, deg, labels):
    Lf, T, Hd, So = 0.95, 0.04, 0.80, 0.04
    u = lambda q: np.array([np.cos(q), -np.sin(q)])
    n = lambda q: np.array([-np.sin(q), -np.cos(q)])
    for x0, x1 in [(-1.05, -0.015), (1.00, 1.45)]:
        ax.add_patch(Rectangle((x0, 0.0), x1 - x0, 0.12, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))

    def leaf(q, **kw):
        return Polygon([np.zeros(2), Lf * u(q), Lf * u(q) - T * n(q), -T * n(q)], **kw)

    q0, q = 0.0, np.radians(deg)
    ax.add_patch(leaf(q0, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(leaf(q, ec=INK, fc='white', lw=1.1, zorder=5))
    pH = lambda a: Hd * u(a) + So * n(a)
    r = np.linalg.norm(pH(0))
    ang = lambda p: np.degrees(np.arctan2(p[1], p[0]))
    if deg > 12:                                                      # 把手走過的圓弧與箭頭
        ax.add_patch(Arc((0, 0), 2 * r, 2 * r, theta1=ang(pH(q)) + 4, theta2=ang(pH(q0)), color=INK, lw=.9,
                         ls=(0, (4, 2)), zorder=6))
        arrow(ax, M.rot([r, 0], np.radians(ang(pH(q)) + 7)), M.rot([r, 0], np.radians(ang(pH(q)) + 1.5)),
              lw=.9, scale=9)
    if deg > 1:
        ax.add_patch(Arc((0, 0), .36, .36, theta1=-deg, theta2=0, color=INK, lw=.8, zorder=6))
    M.handle_dot(ax, pH(q0), ghost=True)
    M.handle_dot(ax, pH(q))
    b = door_state(deg)
    done = P[P[:, 3] < deg, :2]
    trail = np.vstack([done, b[:2]]) if len(done) else b[None, :2]
    if len(trail) > 1:
        ax.plot(trail[:, 0], trail[:, 1], color='#7a7a7a', lw=1.3, ls=(0, (1, 1.4)), zorder=7)
    b0 = P[0]
    M.ghost_base(ax, b0[:2])
    M.arm(ax, M.mount(b0[:2], np.radians(b0[2])), pH(q0), ghost=True)
    robot_plan(ax, b[:2], yaw=np.radians(b[2]))
    M.arm(ax, M.mount(b[:2], np.radians(b[2])), pH(q), bend=1)
    ax.plot(*np.zeros(2), 'o', ms=4.2, color=INK, zorder=12)
    text(ax, -.30, .27, r'鉸鏈 $p_h$', 11)
    ax.add_patch(Circle((-.13, -.12), .04, ec=INK, fc='white', lw=.8, zorder=12))
    for sx in (-1, 1):
        line(ax, [(-.13 - .028, -.12 - .028 * sx), (-.13 + .028, -.12 + .028 * sx)], lw=.8, zorder=13)
    text(ax, -.30, -.12, r'$a_h$', 11)
    text(ax, .50, .27, r'門扇（$\phi_0$）', 11)
    text(ax, .86, -.12, r'$p_{H,0}$', 11, ha='left')
    if labels:                                                        # 終點畫面：與論文圖相同的標註
        arrow(ax, P[3, :2], (P[3, :2] + P[4, :2]) / 2, lw=1.0, scale=8).set_color('#7a7a7a')
        text(ax, .30, -.22, r'$\phi-\phi_0$', 11, ha='left')
        text(ax, -.03, -.40, r'門扇（$\phi$）', 11, ha='right')
        text(ax, .14, -.91, r'$p_H(\phi)$', 11, ha='left')
        text(ax, .50, -.99, '底盤路徑', 10.5, ha='left', color='#555555')
        text(ax, .45, -.44, '把手圓弧', 10.5, rotation=-52)


def drawer_panel(ax, lam, labels):
    to_fig = lambda X, Y: np.array([Y - M.DR_CENTRE_Y, -(X - M.DR_FRONT_X)])
    W, D = 0.60, 0.375
    ax.add_patch(Rectangle((-W / 2 - .08, D), W + .16, .10, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))
    ax.add_patch(Rectangle((-W / 2, 0), W, D, ec=INK, fc='white', lw=1.0, zorder=3))
    text(ax, W / 2 + .05, D - .07, '櫃體', 10.5, ha='left')
    bw, bd = 0.50, 0.30
    ax.add_patch(Rectangle((-bw / 2, .01), bw, bd, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(Rectangle((-bw / 2, .01 - lam), bw, bd, ec=INK, fc='#f4f4f4', lw=1.1, zorder=5))
    ax.add_patch(Rectangle((-bw / 2 - .02, -lam - .015), bw + .04, .025, ec=INK, fc=LIGHT, lw=1.0, zorder=6))
    hx = M.DR_HANDLE_Y - M.DR_CENTRE_Y
    pH0, pH = np.array([hx, -.04]), np.array([hx, -.04 - lam])
    for p, g in [(pH0, True), (pH, False)]:
        line(ax, [p + [-.10, 0], p + [.10, 0]], lw=1.2 if g else 2.2, color=GRAY if g else INK, zorder=7)
        M.handle_dot(ax, p, ghost=g)
    arrow(ax, (W / 2 + .24, .02), (W / 2 + .24, -.30), lw=1.0, scale=9)
    text(ax, W / 2 + .31, -.14, r'$a_d$', 11, ha='left')
    if lam > .02:                                                     # 開度 λ 的尺寸線隨拉出長出
        xd = -W / 2 - .12
        line(ax, [(xd, .01), (xd, .01 - lam)], lw=.8)
        for y in (.01, .01 - lam):
            line(ax, [(xd - .03, y), (xd + .03, y)], lw=.8)
            line(ax, [(xd + .03, y), (-bw / 2, y)], lw=.5, color=GRAY, ls=':')
    text(ax, pH0[0], pH0[1] + .10, r'$p_{H,0}$', 11)
    yaw = lambda d: np.arctan2(-np.cos(np.radians(d)), np.sin(np.radians(d)))
    (X0, Y0, d0), (X1, Y1, d1) = M.DR_BASE
    s = lam / M.DR_OPEN
    b0, y0 = to_fig(X0, Y0), yaw(d0)
    b, yb = to_fig(X0 + s * (X1 - X0), Y0 + s * (Y1 - Y0)), yaw(d0 + s * (d1 - d0))
    M.ghost_base(ax, b0)
    M.arm(ax, M.mount(b0, y0), pH0, ghost=True)
    robot_plan(ax, b, yaw=yb)
    M.arm(ax, M.mount(b, yb), pH, bend=1)
    if labels:
        xd = -W / 2 - .12
        text(ax, xd - .09, .01 - lam / 2, r'$\lambda$', 12)
        text(ax, pH[0] + .13, pH[1] - .03, r'$p_H(\lambda)$', 11, ha='left')
        b1 = to_fig(X1, Y1)
        arrow(ax, (b0[0] + .40, b0[1]), (b1[0] + .40, b1[1]), lw=1.0, scale=9)
        text(ax, b0[0] + .47, (b0[1] + b1[1]) / 2, '底盤後退', 10.5, ha='left')


def figure(deg, lam, labels):
    fig = plt.figure(figsize=(7.4, 3.5))
    axa = fig.add_axes([.0, .11, .57, .88]); axb = fig.add_axes([.59, .11, .41, .88])
    for ax, xl, yl in [(axa, (-1.08, 1.48), (-1.32, .42)), (axb, (-.58, 1.02), (-1.32, .56))]:
        ax.set(xlim=xl, ylim=yl); ax.set_aspect('equal'); ax.set_axis_off(); ax.set_anchor('S')
    door_panel(axa, deg, labels); drawer_panel(axb, lam, labels)
    fig.text(.285, .035, '(a) 門扇：底盤隨開門移向鉸鏈側', fontproperties=FONT, fontsize=11.5, ha='center')
    fig.text(.795, .035, '(b) 抽屜：底盤沿滑軌後退', fontproperties=FONT, fontsize=11.5, ha='center')
    return fig


def main():
    final = figure(85.0, M.DR_OPEN, True)                            # 終點畫面決定裁切範圍，所有格共用
    final.canvas.draw()
    bbox = final.get_tightbbox(final.canvas.get_renderer()).padded(.04)
    plt.close(final)
    dpi = WIDTH_PX / bbox.width

    def render(deg, lam, labels, out):
        f = figure(deg, lam, labels)
        f.savefig(out, dpi=dpi, bbox_inches=bbox, facecolor='white')
        plt.close(f)

    tmp = Path(tempfile.mkdtemp(prefix="slide26_frames_"))
    n_move = round(T_MOVE * FPS)
    smooth = lambda x: x * x * x * (10 - 15 * x + 6 * x * x)
    seq = ([(85.0, M.DR_OPEN, True)] * round(T_HOLD_END * FPS) + [(0.0, 0.0, False)] * round(T_HOLD_START * FPS)
           + [(float(door_of_t(k / (n_move - 1) * T_REC[-1])), M.DR_OPEN * smooth(k / (n_move - 1)), False)
              for k in range(n_move)])
    cache = {}
    for i, (deg, lam, lab) in enumerate(seq):
        key = (round(deg, 6), round(lam, 6), lab)
        dst = tmp / f"f{i:04d}.png"
        if key in cache:
            shutil.copyfile(cache[key], dst)
        else:
            render(deg, lam, lab, dst)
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
    print(gif, gif.stat().st_size, mp4, mp4.stat().st_size, round(len(seq) / FPS, 2), "s")


if __name__ == "__main__":
    main()
