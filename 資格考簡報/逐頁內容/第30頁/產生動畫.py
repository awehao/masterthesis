#!/usr/bin/env python3
"""第 30 頁左圖（論文圖 4.2 三種導航布局）的動畫版：重播本研究方法在各布局的實際實驗記錄。

靜態部分（牆、已知／未知障礙、預定導航路線、行人路段、起終點、圖例）與論文圖程式
（預口試論文/第四章_最新實驗重整版/build_navigation_layouts.py）相同，讀同一組場景檔。
動態部分取自 重播資料_三布局.json（抽取重播資料.py 從 rosbag 抽出）：
  * 機器人：實際位置（藍色圓）與走過的軌跡（藍色實線）；
  * 行人：模擬器中的實際位置，顏色同其路段（交會行人綠、其他行人灰）；
  * 每格右上角是記錄中的實際時間。三個布局到達時間不同（76.8 s、68.6 s、182.8 s），
    各自依比例縮放到同一段播放時間，同時開始、同時到達；
  * 圖例標題右邊在播放時多一行「（播放：實際記錄）」，終點畫面拿掉；藍圓＝機器人（同路線色），綠／灰圓＝行人（同路段色）。
終點畫面＝原圖。播放順序：終點畫面（第一格）→ 起點 → 重播 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：左_三種導航布局_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import json
import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
import 動畫共用 as A                                                 # noqa: E402

font = ROOT / "預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(font)
family = font_manager.FontProperties(fname=font).get_name()
plt.rcParams.update({
    "font.family": [family, "DejaVu Sans"], "font.size": 14,
    "axes.unicode_minus": False, "savefig.facecolor": "white",
    "axes.spines.top": False, "axes.spines.right": False,
})
COL = {"known": "#50545a", "unknown": "#b45242", "route": "#245b88",
       "encounter": "#28745c", "background": "#92989e", "goal": "#b27926"}
REPLAY = json.loads((HERE / "重播資料_三布局.json").read_text())
T_MOVE = 8.0                                                         # 播放秒數（三格同步）


def draw_model(ax, model, pose, unknown=False):
    x, y, yaw = pose
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    for collision in model.findall("./link/collision"):
        local = list(map(float, collision.findtext("pose", "0 0 0 0 0 0").split()))
        center = np.array([x, y]) + rot @ local[:2]
        angle = yaw + local[5]
        color = COL["unknown"] if unknown else COL["known"]
        style = dict(facecolor="#f6dfd9" if unknown else color, edgecolor=color,
                     linewidth=.8 if unknown else .35, hatch="////" if unknown else None, zorder=4)
        size = collision.findtext("./geometry/box/size")
        radius = collision.findtext("./geometry/cylinder/radius")
        if size:
            sx, sy = list(map(float, size.split()))[:2]
            corners = np.array([[-sx / 2, -sy / 2], [sx / 2, -sy / 2], [sx / 2, sy / 2], [-sx / 2, sy / 2]])
            rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
            ax.add_patch(Polygon(corners @ rotation.T + center, **style))
        elif radius:
            ax.add_patch(Circle(center, float(radius), **style))


def draw_layout(ax, layout, title):
    stem = ROOT / "evaluation/experiments/n1_scenarios" / (layout + "_crossing_k1")
    scene = yaml.safe_load(stem.with_suffix(".yaml").read_text())
    meta = json.loads(stem.with_name(stem.name + "_meta.json").read_text())
    xml = (ROOT / "src/ammr_bringup/worlds" / (layout + ".sdf")).read_text()
    world = ET.fromstring(re.sub(r"<!--.*?-->", "", xml, flags=re.S)).find("world")
    models = {m.get("name"): m for m in world.findall("model")}
    for name, model in models.items():
        if name.startswith(("wall", "known_obs")):
            p = list(map(float, model.findtext("pose", "0 0 0 0 0 0").split()))
            draw_model(ax, model, (p[0], p[1], p[5]))
    for ob in scene["unknown_static"]:
        draw_model(ax, models[ob["name"]], (ob["x"], ob["y"], ob["yaw"]), True)
    roles = {m["name"]: m["role"] for m in meta["movers"]}
    active = [d for d in scene["dynamic_obstacles"] if d["speed"] > 0]
    colors = {}
    for d in active:
        encounter = not roles[d["name"]].startswith("background")
        color = COL["encounter"] if encounter else COL["background"]
        colors[d["name"]] = color
        ax.annotate("", xy=d["end"], xytext=d["start"], zorder=3,
                    arrowprops=dict(arrowstyle="<->", color=color, lw=1.4 if encounter else 1.0,
                                    mutation_scale=9, shrinkA=0, shrinkB=0))
    path = np.array(meta["path"])
    ax.plot(path[:, 0], path[:, 1], "--", color=COL["route"], lw=1.5, zorder=5)
    ax.plot(*meta["start"], "o", ms=8, mfc=COL["route"], mec="white", mew=1, zorder=6)
    ax.plot(*meta["goal"], "*", ms=13, mfc=COL["goal"], mec="white", mew=.6, zorder=6)
    ax.set(xlim=(-1.5, 18.5), ylim=(-1.5, 18.5), aspect="equal",
           xlabel="世界座標 x（m）", ylabel="世界座標 y（m）")
    ax.set_xticks([0, 5, 10, 15]); ax.set_yticks([0, 5, 10, 15])
    ax.tick_params(labelsize=13)
    ax.set_title(title, fontsize=17, loc="left", pad=10)

    # 播放用的動態元件（終點畫面隱藏）
    rep = REPLAY[layout]
    dyn = {"trail": ax.plot([], [], "-", color=COL["route"], lw=1.8, zorder=7, solid_capstyle="round")[0],
           "robot": Circle((0, 0), .42, fc=COL["route"], ec="white", lw=1.0, zorder=9),
           "peds": {}, "rep": rep,
           "clock": ax.text(18.2, 18.0, "", fontsize=13, ha="right", va="top", color=COL["route"], zorder=10,
                            bbox=dict(fc="white", ec="none", pad=1.5))}
    ax.add_patch(dyn["robot"])
    for name, color in colors.items():
        if name in rep["peds"]:
            c = Circle((0, 0), .34, fc=color, ec="white", lw=.8, zorder=8)
            ax.add_patch(c)
            dyn["peds"][name] = c
    return dyn


def set_time(dyns, extra, u):
    """u＝None：終點畫面（原圖）；否則 0–1 的播放進度。"""
    for d in dyns:
        show = u is not None
        for art in [d["trail"], d["robot"], d["clock"], *d["peds"].values()]:
            art.set_visible(show)
        if not show:
            continue
        rep = d["rep"]
        robot = np.array(rep["robot"])
        k = min(len(robot) - 1, int(round(u * (len(robot) - 1))))
        d["trail"].set_data(robot[:k + 1, 0], robot[:k + 1, 1])
        d["robot"].set_center(tuple(robot[k]))
        for name, c in d["peds"].items():
            c.set_center(tuple(rep["peds"][name][k]))
        d["clock"].set_text(f"{k * rep['dt']:.0f} s")
    for art in extra:
        art.set_visible(u is not None)


def main():
    fig, axes = plt.subplots(2, 2, figsize=(8.4, 7.9))
    fig.subplots_adjust(left=.09, right=.99, bottom=.075, top=.95, wspace=.29, hspace=.32)
    layouts = [("n1_bigarena", "（一）多房間"), ("n1_office", "（二）辦公室走廊"),
               ("n1_warehouse", "（三）倉儲貨架")]
    dyns = [draw_layout(ax, key, title) for ax, (key, title) in zip(axes.flat, layouts)]
    key = axes[1, 1]
    key.set_axis_off()
    key.text(.02, .96, "圖例", fontsize=18, va="top", transform=key.transAxes)
    handles = [
        Patch(fc=COL["known"], label="已知牆體與靜態障礙"),
        Patch(fc="#f6dfd9", ec=COL["unknown"], hatch="////", label="未知靜態障礙"),
        Line2D([], [], color=COL["route"], ls="--", lw=1.5, label="預定導航路線"),
        Line2D([], [], color=COL["encounter"], marker="<", markevery=[0], lw=1.5, label="交會行人路段"),
        Line2D([], [], color=COL["background"], marker="<", markevery=[0], lw=1.2, label="其他行人路段"),
        Line2D([], [], color=COL["route"], marker="o", ls="none", ms=8, label="起點"),
        Line2D([], [], color=COL["goal"], marker="*", ls="none", ms=12, label="終點"),
    ]
    key.legend(handles=handles, loc="upper left", bbox_to_anchor=(0, .86), frameon=False, fontsize=15,
               labelspacing=.65, handlelength=2.1, borderaxespad=0)
    extra = [key.text(.25, .945, "（播放：實際記錄）", fontsize=12.5, va="top", color=COL["route"],
                      transform=key.transAxes)]

    set_time(dyns, extra, None)
    fig.canvas.draw()
    bbox = fig.get_tightbbox(fig.canvas.get_renderer()).padded(.08)
    dpi = 1100 / bbox.width
    seq = [None] * A.frames(2.0) + [0.0] * A.frames(0.5) + A.ramp(T_MOVE, 0.0, 1.0, ease=False) \
        + [1.0] * A.frames(0.6)
    tmp = Path(tempfile.mkdtemp(prefix="slide30_"))
    last = object(); last_file = None
    for i, u in enumerate(seq):
        dst = tmp / f"f{i:04d}.png"
        if u == last and last_file is not None:
            dst.write_bytes(last_file.read_bytes()); continue
        set_time(dyns, extra, u)
        fig.savefig(dst, dpi=dpi, bbox_inches=bbox, facecolor="white")
        last, last_file = u, dst
    plt.close(fig)
    A.encode(tmp, HERE, "左_三種導航布局_動畫", colors=96, n_frames=len(seq))


if __name__ == "__main__":
    main()
