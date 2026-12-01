"""Regenerate the scene maps and the representative trajectory figure for the thesis.

Reads the registered scenes, the original plotting code and the audited experiment
snapshot. No simulation. Thesis style: DFKai-SB text, no in-figure titles or notes
(explanations live in the LaTeX captions), room names follow Chapter 2.
"""
from pathlib import Path
import hashlib
import json
import sys
import importlib

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'evaluation/experiments').is_dir())
PLOTS = ROOT / '第八次進度報告素材/產生程式'
sys.path.insert(0, str(PLOTS))
restricted = importlib.import_module('build_m8_w1_restricted_map')
layouts = importlib.import_module('build_m8_e0_layout_maps')
from matplotlib import font_manager
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.text import Text
import yaml

OUT = HERE / 'figsrc/ch04'
OUT.mkdir(parents=True, exist_ok=True)
KAIU = HERE.parent / 'overleaf/fonts/kaiu.ttf'
font_manager.fontManager.addfont(str(KAIU))
KAIU_NAME = font_manager.FontProperties(fname=str(KAIU)).get_name()

# 顯示名稱：與第二、四章正文一致；格局 A/B 改中文序號；場景中的灰色物件為導航地圖外的未知障礙物。
RENAME = [('格局 A', '格局一'), ('格局 B', '格局二'),
          ('客廳／通行區', '客廳'), ('起始房', '臥室'), ('取物區', '右側房間'),
          ('既有障礙物', '未知障礙物'), ('靜態障礙物', '未知障礙物')]
# 圖層級的標題與註解移到 LaTeX 圖說，不留在圖內。
HIDE_FIGURE_TEXT = ('受限空間配置', '新增方盒尺寸', '依 E0', '綠色虛線對應', '門扇以關閉位置示意')

_original_savefig = Figure.savefig


def thesis_style(fig, *args, **kwargs):
    fig.canvas.draw()
    figure_level = set(fig.texts) | ({fig._suptitle} if getattr(fig, '_suptitle', None) else set())
    for artist in fig.findobj(Text):
        text = artist.get_text()
        if not text:
            continue
        if artist in figure_level and text.startswith(HIDE_FIGURE_TEXT):
            artist.set_visible(False)
            continue
        for old, new in RENAME:
            text = text.replace(old, new)
        artist.set_text(text)
        artist.set_fontfamily([KAIU_NAME, 'DejaVu Sans'])
    return _original_savefig(fig, *args, **kwargs)


Figure.savefig = thesis_style
restricted.OUT = OUT
restricted.STEM = 'w1_constrained_layout'
restricted.main()

items = {}
for key, path in layouts.SCENES.items():
    scene = json.loads(path.read_text())
    obstacle_path = ROOT / scene['obstacles']['path']
    door_path = ROOT / scene['door']['asset']
    drawer_path = ROOT / scene['drawer']['asset']
    for p, expected in [(obstacle_path, scene['obstacles']['sha256']),
                        (door_path, scene['door']['sha256']),
                        (drawer_path, scene['drawer']['sha256'])]:
        assert hashlib.sha256(p.read_bytes()).hexdigest() == expected
    items[key] = (scene, json.loads(obstacle_path.read_text()),
                  yaml.safe_load(door_path.read_text()), yaml.safe_load(drawer_path.read_text()))
layouts.OUT = OUT
layouts.STEM = 'e0_layouts'
plt = layouts.M.setup_rendering()
layouts.save_maps(plt, items, ['A', 'B'])

# ---------------------------------------------------------------- 代表案例：軌跡疊合格局一平面圖
D = json.loads((HERE / 'data/experiment_snapshot.json').read_text())
r = D['representative']
assert r['run'] == layouts.REFERENCE_RUNS['A'], '代表案例須為格局一的參考趟'
t = np.array(r['time']); q = np.array(r['q_a']); xy = np.array(r['base_xy'])
start = next(e['t'] for e in r['events'] if e['what'] == 'd2_takeover')
use = t >= start
t, q, xy = t[use] - start, q[use], xy[use]
EVENTS = ['pass_start', 'pick_binned', 'pick_dr_closed', 'pick_door_closed']
marks = sorted(e['t'] - start for e in r['events'] if e['what'] in EVENTS)
assert len(marks) == 5, marks            # 開門完成、兩次收納、關抽屜、回程關門
TRACK, MARK = '#245b88', '#a94935'

plt = layouts.M.setup_rendering()
plt.rcParams['mathtext.fontset'] = 'stix'
fig = plt.figure(figsize=(7.6, 6.75))
gs = fig.add_gridspec(2, 2, height_ratios=[1.12, 1], hspace=.30, wspace=.30,
                      left=.09, right=.98, top=.95, bottom=.16)
axm = fig.add_subplot(gs[0, :])
scene, obstacles, door, drawer = items['A']
layouts.draw_map(axm, scene, obstacles, door, drawer, 'A', 9.0)
axm.set_anchor('N')
d = layouts.display_xy(xy)
axm.plot(d[:, 0], d[:, 1], color=TRACK, lw=1.25, zorder=8, solid_capstyle='round')
offsets = [(-.55, .55), (.55, .55), (-1.05, .05), (1.05, -.35), (.55, .55)]
for i, (tm, off) in enumerate(zip(marks, offsets), start=1):
    p = d[int(np.argmin(np.abs(t - tm)))]
    axm.plot(*p, 'o', ms=3.2, color=MARK, zorder=9)
    axm.annotate(str(i), xy=p, xytext=(p[0] + off[0], p[1] + off[1]), ha='center', va='center',
                 fontsize=8.5, color='white', zorder=10,
                 bbox=dict(boxstyle='circle,pad=0.18', fc=MARK, ec='none'),
                 arrowprops=dict(arrowstyle='-', lw=.6, color=MARK))
axm.set_title('(a) 底盤軌跡（格局一）', fontsize=12, pad=6)

speed = np.linalg.norm(np.gradient(xy, t, axis=0), axis=1)
av = fig.add_subplot(gs[1, 0])
av.plot(t, speed, color=TRACK, lw=.9)
av.axhline(.26, color='.45', lw=.8, ls=':')
av.set(xlabel='任務時間（s）', ylabel='底盤速度（m/s）', ylim=(0, .42))
av.set_title('(b) 平移速度', fontsize=12, pad=16)
aq = fig.add_subplot(gs[1, 1], sharex=av)
for i in range(6):
    aq.plot(t, np.degrees(q[:, i]), lw=.85, label=f'$q_{i + 1}$')
aq.set(xlabel='任務時間（s）', ylabel='關節角（度）')
aq.set_title('(c) 手臂構型', fontsize=12, pad=16)
for ax in (av, aq):
    ax.grid(axis='y', color='.88', lw=.7); ax.set_axisbelow(True)
    ax.spines[['top', 'right']].set_visible(False)
    top = ax.get_ylim()[1]
    for i, tm in enumerate(marks, start=1):
        ax.axvline(tm, color='.6', lw=.7, ls='--')
        ax.text(tm, top, str(i), ha='center', va='bottom', fontsize=7.5, color='white',
                bbox=dict(boxstyle='circle,pad=0.15', fc=MARK, ec='none'), clip_on=False)
fig.legend(handles=[Line2D([], [], color=TRACK, lw=1.3, label='底盤軌跡'),
                    Line2D([], [], color='.45', lw=.8, ls=':', label='名目參考速度 0.26 m/s')]
           + aq.get_legend_handles_labels()[0], loc='lower center', ncol=4, frameon=False,
           fontsize=9.5, bbox_to_anchor=(.5, 0), columnspacing=1.2, handlelength=1.6)
for suffix in ['png', 'pdf', 'svg']:
    fig.savefig(OUT / f'e0_representative_motion.{suffix}', dpi=260, bbox_inches='tight',
                pad_inches=.10, facecolor='white')
plt.close(fig)
(HERE / 'figsrc/ch04/e0_representative_motion_來源.json').write_text(json.dumps(dict(
    run=r['run'], layout='A', events=EVENTS, marks_s=[round(x, 2) for x in marks],
    speed='位姿差分（0.1 s 取樣）；名目參考 0.26 m/s，逐軸上限 0.2775 m/s，斜向合成可高於名目值',
    orientation='平面圖座標：橫軸 y、縱軸 −x（與格局圖相同）'), ensure_ascii=False, indent=1) + '\n')
print('Scene maps and representative trajectory regenerated in thesis style.')
