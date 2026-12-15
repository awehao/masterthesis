#!/usr/bin/env python3
"""第 26 頁左圖（論文圖 3.8 門扇與抽屜操作俯視示意）的動畫版：底盤與手臂都用實際記錄。

12/15 Howard：「26 很像只有底盤在動沒有協調感」。論文圖的手臂是兩段示意線，只連底盤與把手，
動起來像被拖著走；這版改用住宅任務第 321 趟的記錄（動畫資料_第321趟.json，由 log.npz 抽出）：
  * 底盤位姿與六個手臂關節角逐點取自記錄，手臂以全身 URDF 正向運動學
    （預口試論文/overleaf/figsrc/ch03/method_scene_geometry.frames）投影到俯視圖：
    手臂基座 → 肘 → 腕 → TCP，手臂改藍色以和底盤區分；
  * (a) 門扇：門角取自同一筆記錄（抓持 0° → 85° 放手，9.45 s）；門鉸鏈在地圖原點，
    記錄的 TCP 與門模型算出的把手位置相差數 mm，故把手、門扇照模型畫；
  * (b) 抽屜：開度＝TCP 沿拉出方向（地圖 +x）的位移（0 → 0.20 m，2.85 s）；
    論文圖把把手畫在面板前 3.5 cm 以便辨識，這裡把整台機器人（底盤＋手臂）一起平移同樣距離，
    讓 TCP 落在畫出的把手上，相對運動不變；
  * 門扇以實際速度的 2 倍播放（4.7 s）；12/15 Howard 要門與抽屜同時動，抽屜記錄（2.85 s）
    拉長到同一段時間播放（約實際速度的 0.6 倍），兩段同時開始、同時結束。
其餘牆、門扇、櫃體、標註沿用論文圖程式（build_mechanism_topview.py）的幾何與畫風。
移動中只畫幾何，隨物件移動的標註在終點畫面出現。

播放順序：終點畫面（第一格，匯出 PDF／列印時顯示）→ 回到起點 → 播放 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_門扇與抽屜操作俯視_動畫.gif（PowerPoint 換圖即可自動循環播放）、左_門扇與抽屜操作俯視_動畫.mp4
"""
from pathlib import Path
import json
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG))
import numpy as np                                                   # noqa: E402
import matplotlib.patheffects as pe                                  # noqa: E402
from matplotlib.patches import Arc, Circle, Polygon, Rectangle       # noqa: E402
import build_mechanism_topview as M                                  # noqa: E402
from method_diagrams import FONT, INK, GRAY, LIGHT, arrow, line, plt, robot_plan, text   # noqa: E402
from method_scene_geometry import frames                             # noqa: E402

NAME = "左_門扇與抽屜操作俯視_動畫"
FPS = 25
T_HOLD_END, T_HOLD_START = 2.0, 0.6
SPEEDUP = 2.0
WIDTH_PX = 1500
ARM_FILL = "#8fb0e6"
DATA = json.loads((HERE / "動畫資料_第321趟.json").read_text())
COLS = DATA["cols"]
DOOR = np.array(DATA["door"])
DRAWER = np.array(DATA["drawer"])
ARM_LINKS = ("link_base", "link3", "link5", "link_tcp")              # 俯視：手臂基座、肘、腕、TCP


def col(a, name):
    return a[:, COLS.index(name)]


def state(a, tt):
    """記錄在時間 tt 的底盤 (x, y, yaw)、手臂關節角與門角（線性內插）。"""
    t = col(a, "t")
    v = np.array([np.interp(tt, t, a[:, k]) for k in range(a.shape[1])])
    return v[1:4], v[4:10], v[10]


def arm_points(base, q, to=lambda p: p, shift=(0.0, 0.0)):
    f = frames(base, q)
    return np.array([to(f[k][:2, 3]) for k in ARM_LINKS]) + np.asarray(shift)


def draw_arm(ax, pts, ghost=False):
    if ghost:
        ax.plot(pts[:, 0], pts[:, 1], color=GRAY, lw=1.0, ls=(0, (3, 2)), zorder=6)
        return
    ax.plot(pts[:, 0], pts[:, 1], color=ARM_FILL, lw=4.4, solid_capstyle="round", solid_joinstyle="round",
            zorder=9, path_effects=[pe.Stroke(linewidth=5.8, foreground=INK), pe.Normal()])
    for p in pts[:-1]:
        ax.add_patch(Circle(p, .024, ec=INK, fc="white", lw=.8, zorder=10))


T_DOOR = col(DOOR, "t")
T_DRAW = col(DRAWER, "t")
DUR_DOOR = T_DOOR[-1] - T_DOOR[0]
DUR_DRAW = T_DRAW[-1] - T_DRAW[0]


def door_panel(ax, tt, labels):
    Lf, T, Hd, So = 0.95, 0.04, 0.80, 0.04
    u = lambda q: np.array([np.cos(q), -np.sin(q)])
    n = lambda q: np.array([-np.sin(q), -np.cos(q)])
    for x0, x1 in [(-1.05, -0.015), (1.00, 1.45)]:
        ax.add_patch(Rectangle((x0, 0.0), x1 - x0, 0.12, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))

    def leaf(q, **kw):
        return Polygon([np.zeros(2), Lf * u(q), Lf * u(q) - T * n(q), -T * n(q)], **kw)

    base, q_arm, deg = state(DOOR, tt)
    q0, q = 0.0, np.radians(deg)
    ax.add_patch(leaf(q0, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(leaf(q, ec=INK, fc='white', lw=1.1, zorder=5))
    pH = lambda a: Hd * u(a) + So * n(a)
    r = np.linalg.norm(pH(0))
    ang = lambda p: np.degrees(np.arctan2(p[1], p[0]))
    if deg > 12:
        ax.add_patch(Arc((0, 0), 2 * r, 2 * r, theta1=ang(pH(q)) + 4, theta2=ang(pH(q0)), color=INK, lw=.9,
                         ls=(0, (4, 2)), zorder=6))
        arrow(ax, M.rot([r, 0], np.radians(ang(pH(q)) + 7)), M.rot([r, 0], np.radians(ang(pH(q)) + 1.5)),
              lw=.9, scale=9)
    if deg > 1:
        ax.add_patch(Arc((0, 0), .36, .36, theta1=-deg, theta2=0, color=INK, lw=.8, zorder=6))
    M.handle_dot(ax, pH(q0), ghost=True)
    M.handle_dot(ax, pH(q))
    done = T_DOOR <= tt
    trail = np.vstack([DOOR[done][:, 1:3], base[:2]])
    if len(trail) > 1:
        ax.plot(trail[:, 0], trail[:, 1], color='#7a7a7a', lw=1.3, ls=(0, (1, 1.4)), zorder=7)
    b0, qa0, _ = state(DOOR, T_DOOR[0])
    M.ghost_base(ax, b0[:2])
    draw_arm(ax, arm_points(b0, qa0), ghost=True)
    robot_plan(ax, base[:2], yaw=base[2])
    draw_arm(ax, arm_points(base, q_arm))
    ax.plot(*np.zeros(2), 'o', ms=4.2, color=INK, zorder=12)
    text(ax, -.30, .27, r'鉸鏈 $p_h$', 11)
    ax.add_patch(Circle((-.13, -.12), .04, ec=INK, fc='white', lw=.8, zorder=12))
    for sx in (-1, 1):
        line(ax, [(-.13 - .028, -.12 - .028 * sx), (-.13 + .028, -.12 + .028 * sx)], lw=.8, zorder=13)
    text(ax, -.30, -.12, r'$a_h$', 11)
    text(ax, .50, .27, r'門扇（$\phi_0$）', 11)
    text(ax, .86, -.12, r'$p_{H,0}$', 11, ha='left')
    if labels:
        dd = col(DOOR, "door_deg")
        pa = DOOR[np.searchsorted(dd, 30.0), 1:3]
        pb = DOOR[np.searchsorted(dd, 36.0), 1:3]
        arrow(ax, pa, pb, lw=1.0, scale=8).set_color('#7a7a7a')
        text(ax, .30, -.22, r'$\phi-\phi_0$', 11, ha='left')
        text(ax, -.03, -.40, r'門扇（$\phi$）', 11, ha='right')
        text(ax, .14, -.91, r'$p_H(\phi)$', 11, ha='left')
        text(ax, .50, -.99, '底盤路徑', 10.5, ha='left', color='#555555')
        text(ax, .45, -.44, '把手圓弧', 10.5, rotation=-52)


def to_fig(p):
    return np.array([p[1] - M.DR_CENTRE_Y, -(p[0] - M.DR_FRONT_X)])


def drawer_panel(ax, tt, labels):
    W, D = 0.60, 0.375
    ax.add_patch(Rectangle((-W / 2 - .08, D), W + .16, .10, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))
    ax.add_patch(Rectangle((-W / 2, 0), W, D, ec=INK, fc='white', lw=1.0, zorder=3))
    text(ax, W / 2 + .05, D - .07, '櫃體', 10.5, ha='left')
    base, q_arm, _ = state(DRAWER, tt)
    b0, qa0, _ = state(DRAWER, T_DRAW[0])
    tcp0 = frames(b0, qa0)["link_tcp"][:2, 3]
    lam = max(0.0, frames(base, q_arm)["link_tcp"][0, 3] - tcp0[0])   # 沿拉出方向（地圖 +x）的位移
    hx = M.DR_HANDLE_Y - M.DR_CENTRE_Y
    pH0 = np.array([hx, -.04])
    shift = pH0 - to_fig(tcp0)                                        # 整台機器人平移，TCP 對齊畫出的把手
    bw, bd = 0.50, 0.30
    ax.add_patch(Rectangle((-bw / 2, .01), bw, bd, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(Rectangle((-bw / 2, .01 - lam), bw, bd, ec=INK, fc='#f4f4f4', lw=1.1, zorder=5))
    ax.add_patch(Rectangle((-bw / 2 - .02, -lam - .015), bw + .04, .025, ec=INK, fc=LIGHT, lw=1.0, zorder=6))
    pH = np.array([hx, -.04 - lam])
    for p, g in [(pH0, True), (pH, False)]:
        line(ax, [p + [-.10, 0], p + [.10, 0]], lw=1.2 if g else 2.2, color=GRAY if g else INK, zorder=7)
        M.handle_dot(ax, p, ghost=g)
    arrow(ax, (W / 2 + .24, .02), (W / 2 + .24, -.30), lw=1.0, scale=9)
    text(ax, W / 2 + .31, -.14, r'$a_d$', 11, ha='left')
    xd = -W / 2 - .12
    if lam > .02:
        line(ax, [(xd, .01), (xd, .01 - lam)], lw=.8)
        for y in (.01, .01 - lam):
            line(ax, [(xd - .03, y), (xd + .03, y)], lw=.8)
            line(ax, [(xd + .03, y), (-bw / 2, y)], lw=.5, color=GRAY, ls=':')
    text(ax, pH0[0], pH0[1] + .10, r'$p_{H,0}$', 11)
    fig_yaw = lambda yaw: np.arctan2(-np.cos(yaw), np.sin(yaw))
    g0 = to_fig(b0[:2]) + shift
    M.ghost_base(ax, g0)
    draw_arm(ax, arm_points(b0, qa0, to_fig, shift), ghost=True)
    robot_plan(ax, to_fig(base[:2]) + shift, yaw=fig_yaw(base[2]))
    draw_arm(ax, arm_points(base, q_arm, to_fig, shift))
    if labels:
        g1 = to_fig(DRAWER[-1, 1:3]) + shift
        text(ax, xd - .09, .01 - lam / 2, r'$\lambda$', 12)
        text(ax, pH[0] + .13, pH[1] - .03, r'$p_H(\lambda)$', 11, ha='left')
        arrow(ax, (g0[0] + .40, g0[1]), (g1[0] + .40, g1[1]), lw=1.0, scale=9)
        text(ax, g0[0] + .47, (g0[1] + g1[1]) / 2, '底盤後退', 10.5, ha='left')


def figure(t_door, t_draw, labels):
    fig = plt.figure(figsize=(7.4, 3.5))
    axa = fig.add_axes([.0, .11, .57, .88]); axb = fig.add_axes([.59, .11, .41, .88])
    for ax, xl, yl in [(axa, (-1.08, 1.48), (-1.32, .42)), (axb, (-.58, 1.02), (-1.32, .56))]:
        ax.set(xlim=xl, ylim=yl); ax.set_aspect('equal'); ax.set_axis_off(); ax.set_anchor('S')
    door_panel(axa, t_door, labels); drawer_panel(axb, t_draw, labels)
    fig.text(.285, .035, '(a) 門扇：底盤隨開門移向鉸鏈側', fontproperties=FONT, fontsize=11.5, ha='center')
    fig.text(.795, .035, '(b) 抽屜：底盤沿滑軌後退', fontproperties=FONT, fontsize=11.5, ha='center')
    return fig


def main():
    final = figure(T_DOOR[-1], T_DRAW[-1], True)                     # 終點畫面決定裁切範圍，所有格共用
    final.canvas.draw()
    bbox = final.get_tightbbox(final.canvas.get_renderer()).padded(.04)
    plt.close(final)
    dpi = WIDTH_PX / bbox.width

    def render(td, tw, labels, out):
        f = figure(td, tw, labels)
        f.savefig(out, dpi=dpi, bbox_inches=bbox, facecolor='white')
        plt.close(f)

    n_move = round(DUR_DOOR / SPEEDUP * FPS)
    seq = [(T_DOOR[-1], T_DRAW[-1], True)] * round(T_HOLD_END * FPS) + [(T_DOOR[0], T_DRAW[0], False)] * round(T_HOLD_START * FPS)
    for k in range(n_move):
        el = k / (n_move - 1) * DUR_DOOR                              # 實際經過時間（記錄時間軸）
        seq.append((T_DOOR[0] + el, T_DRAW[0] + el / DUR_DOOR * DUR_DRAW, False))   # 抽屜按比例拉長，與門同步
    tmp = Path(tempfile.mkdtemp(prefix="slide26_frames_"))
    cache = {}
    for i, (td, tw, lab) in enumerate(seq):
        key = (round(td, 5), round(tw, 5), lab)
        dst = tmp / f"f{i:04d}.png"
        if key in cache:
            shutil.copyfile(cache[key], dst)
        else:
            render(td, tw, lab, dst)
            cache[key] = dst
    gif, mp4 = HERE / f"{NAME}.gif", HERE / f"{NAME}.mp4"
    src = ["-framerate", str(FPS), "-i", str(tmp / "f%04d.png")]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf",
                    "split[a][b];[a]palettegen=max_colors=96:stats_mode=full[p];[b][p]paletteuse=dither=none",
                    "-loop", "0", str(gif)], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2:color=white",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", "-movflags", "+faststart", str(mp4)],
                   check=True)
    shutil.copyfile(tmp / "f0000.png", HERE / f"{NAME}_第一格.png")
    shutil.rmtree(tmp)
    print(gif, gif.stat().st_size, mp4, mp4.stat().st_size, round(len(seq) / FPS, 2), "s")


if __name__ == "__main__":
    main()
