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
plt = layouts.M.setup_rendering()


def save_layouts_stacked():
    """Two layouts stacked vertically so labels stay legible at text width."""
    from matplotlib.patches import Patch
    fig = plt.figure(figsize=(7.4, 9.35))
    fig.patch.set_alpha(0)
    labels, axes = [], []
    for i, key in enumerate(['A', 'B']):
        ax = fig.add_axes([.01, .48 - i * .475, .98, .425])
        scene, obstacles, door, drawer = items[key]
        text_artists, _ = layouts.draw_map(ax, scene, obstacles, door, drawer, key, 10.0)
        ax.title.set_fontsize(12.5)
        labels += text_artists + [ax.title]
        axes.append(ax)
    handles = [
        Patch(facecolor=layouts.WALL, label='牆體'),
        Patch(facecolor=layouts.FURNITURE, edgecolor='#7D8790', label='家具'),
        Patch(facecolor=layouts.UNKNOWN, edgecolor='#68737C', label='未知障礙物'),
        Line2D([], [], color=layouts.GREEN, linestyle=(0, (4, 3)), lw=1.2, label='行人往返路線'),
        Line2D([], [], color=layouts.BLUE, marker='o', mfc='white', linestyle='none', label='起終點'),
    ]
    legend = fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.5, 1.0), ncol=5,
                        frameon=False, fontsize=10.0, handlelength=1.6, columnspacing=1.3)
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in labels + [legend]:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1 and b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    for ax in axes:
        assert not legend.get_window_extent(renderer).overlaps(ax.title.get_window_extent(renderer))
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'e0_layouts.{suffix}', dpi=300, transparent=True, bbox_inches='tight', pad_inches=.06)
    plt.close(fig)


save_layouts_stacked()

# ---------------------------------------------------------------- 代表案例：軌跡疊合格局一平面圖
import xml.etree.ElementTree as ET
from matplotlib.patches import Patch

D = json.loads((HERE / 'data/experiment_snapshot.json').read_text())
r = D['representative']
assert r['run'] == layouts.REFERENCE_RUNS['A'], '代表案例須為格局一的參考趟'
RUN = ROOT / f"evaluation/runs/m8house_d2_unified_{r['run']}"
EV = json.loads((RUN / 'd2_d2w.json').read_text())['events']


def first(what, after=0.0, **match):
    for e in EV:
        if e['what'] == what and e['t'] >= after and all(e.get(k) == v for k, v in match.items()):
            return e['t']
    raise KeyError((what, after, match))


start = first('d2_takeover')
assert abs(start - next(e['t'] for e in r['events'] if e['what'] == 'd2_takeover')) < 1e-6
# 操作階段：自該操作開始接近（或展開手臂）至手臂收妥；名稱與第四章正文一致。
PHASES = [
    ('開門', first('app_start'), first('pass_phase', phase='DRIVE'), '#c07a1c'),
    ('取放圓柱', first('pick_start'), first('pick_stowed'), '#7a5aa6'),
    ('抽屜取筆', first('pick_dr_start'), first('pick_stowed', first('pick_binned', first('pick_dr_start'))), '#b03a2e'),
    ('關抽屜', first('pick_close_unfold_anchor'), first('pick_stowed', first('pick_dr_closed')), '#d0679a'),
    ('回程關門', first('pick_door_close_start'), first('pick_stowed', first('pick_door_closed')), '#8a5a10'),
]
PHASES = [(n, a - start, b - start, c) for n, a, b, c in PHASES]
assert all(PHASES[i][2] <= PHASES[i + 1][1] for i in range(4)), PHASES

t = np.array(r['time']); q = np.array(r['q_a']); xy = np.array(r['base_xy'])
use = t >= start
t, q, xy = t[use] - start, q[use], xy[use]


def arm_chain(urdf):
    """link_base -> link_tcp chain of the URDF hashed by the run (arm only, base-independent)."""
    joints = {j.find('child').get('link'): j for j in ET.parse(urdf).getroot().findall('joint')}
    chain, link = [], 'link_tcp'
    while link != 'link_base':
        j = joints[link]; chain.insert(0, j); link = j.find('parent').get('link')
    return chain


def rpy(rr, pp, yy):
    cr, sr, cp, sp, cy, sy = np.cos(rr), np.sin(rr), np.cos(pp), np.sin(pp), np.cos(yy), np.sin(yy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tcp_in_arm_base(chain, qa):
    T, k = np.eye(4), 0
    for j in chain:
        o = j.find('origin'); A = np.eye(4)
        A[:3, :3] = rpy(*np.array(o.get('rpy').split(), float)); A[:3, 3] = np.array(o.get('xyz').split(), float)
        T = T @ A
        if j.get('type') == 'revolute':
            x, y, z = np.array(j.find('axis').get('xyz').split(), float)
            c, s = np.cos(qa[k]), np.sin(qa[k]); k += 1
            R = np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                          [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                          [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])
            B = np.eye(4); B[:3, :3] = R; T = T @ B
    assert k == 6
    return T[:3, 3]


URDF = ROOT / 'evaluation/models/omni_bot_manip.urdf'
assert any(line.split()[0] == hashlib.sha256(URDF.read_bytes()).hexdigest()
           for line in (RUN / 'versions.sha256').read_text().splitlines() if line.strip()), '模型須與該次紀錄一致'
chain = arm_chain(URDF)
P = np.array([tcp_in_arm_base(chain, qa) for qa in q])
reach = np.hypot(P[:, 0], P[:, 1])                      # 末端至手臂基座之水平距離
dt = float(np.median(np.diff(t))); SMOOTH_S = 1.0
win = int(round(SMOOTH_S / dt)) | 1
raw = np.linalg.norm(np.gradient(xy, t, axis=0), axis=1)
speed = np.convolve(np.pad(raw, win // 2, mode='edge'), np.ones(win) / win, mode='valid')
assert speed.shape == t.shape

TRACK = '#3a4652'
plt = layouts.M.setup_rendering()
plt.rcParams['mathtext.fontset'] = 'stix'
fig = plt.figure(figsize=(7.4, 7.6))
gs = fig.add_gridspec(3, 1, height_ratios=[2.45, 1, 1], hspace=.25, left=.105, right=.985, top=.915, bottom=.07)
axm = fig.add_subplot(gs[0])
scene, obstacles, door, drawer = items['A']
layouts.draw_map(axm, scene, obstacles, door, drawer, 'A', 9.0)
axm.set_title('')
d = layouts.display_xy(xy)
axm.plot(d[:, 0], d[:, 1], color=TRACK, lw=1.0, zorder=8, solid_capstyle='round')
for name, a, b, col in PHASES:
    m = (t >= a) & (t <= b)
    axm.plot(d[m, 0], d[m, 1], color=col, lw=3.0, zorder=9, solid_capstyle='round', alpha=.9)
axm.text(.0, .985, '(a) 底盤軌跡（格局一）', transform=axm.transAxes, ha='left', va='bottom', fontsize=11.5)
fig.legend(handles=[Patch(facecolor=c, alpha=.85, label=n) for n, _, _, c in PHASES], loc='upper center',
           bbox_to_anchor=(.54, 1.0), ncol=5, frameon=False, fontsize=10.5, handlelength=1.4, columnspacing=1.4)
fig.legend(handles=[Line2D([], [], color=TRACK, lw=1.2, label='底盤軌跡'),
                    Line2D([], [], color='.45', lw=.9, ls=':', label='參考速度 0.26 m/s')], loc='upper center',
           bbox_to_anchor=(.54, .968), ncol=2, frameon=False, fontsize=10.5, handlelength=1.6, columnspacing=2.0)

av = fig.add_subplot(gs[1])
ar = fig.add_subplot(gs[2], sharex=av)
av.plot(t, speed, color=TRACK, lw=1.0)
av.axhline(.26, color='.45', lw=.8, ls=':')
av.set(ylabel='速度（m/s）', ylim=(0, .43))
ar.plot(t, reach, color=TRACK, lw=1.0)
ar.set(xlabel='任務時間（s）', ylabel='伸出距離（m）', ylim=(0, .65), xlim=(0, t[-1]))
for ax, tag in ((av, '(b) 平移速度'), (ar, '(c) 手臂末端水平伸出距離')):
    for name, a, b, col in PHASES:
        ax.axvspan(a, b, color=col, alpha=.20, lw=0, zorder=0)
    ax.grid(axis='y', color='.88', lw=.7); ax.set_axisbelow(True)
    ax.spines[['top', 'right']].set_visible(False)
    ax.text(0, 1.03, tag, transform=ax.transAxes, ha='left', va='bottom', fontsize=11.5)
for name, a, b, col in PHASES:
    av.text((a + b) / 2, .41, name, ha='center', va='top', fontsize=9.5, color='#263545')
plt.setp(av.get_xticklabels(), visible=False)
fig.canvas.draw()
rend = fig.canvas.get_renderer()
ph_labels = [x for x in av.texts if x.get_text() in [p[0] for p in PHASES]]
for i in range(len(ph_labels) - 1):
    assert not ph_labels[i].get_window_extent(rend).overlaps(ph_labels[i + 1].get_window_extent(rend)), i
for suffix in ['png', 'pdf', 'svg']:
    fig.savefig(OUT / f'e0_representative_motion.{suffix}', dpi=260, bbox_inches='tight',
                pad_inches=.08, facecolor='white')
plt.close(fig)
(HERE / 'figsrc/ch04/e0_representative_motion_來源.json').write_text(json.dumps(dict(
    run=r['run'], layout='A', events_file=str((RUN / 'd2_d2w.json').relative_to(ROOT)),
    phases_s={n: [round(a, 2), round(b, 2)] for n, a, b, _ in PHASES},
    phase_rule='自該操作開始接近或展開手臂之事件，至手臂收妥之事件',
    speed=f'位姿差分（{dt:.1f} s 取樣）後以 {SMOOTH_S:.0f} s 置中移動平均平滑；參考速度 0.26 m/s，逐軸上限 0.2775 m/s，斜向合成可高於參考速度',
    reach='量測關節角經 link_base→link_tcp 正運動學求末端位置，取其於手臂基座水平面之距離',
    urdf=str(URDF.relative_to(ROOT)), urdf_sha256=hashlib.sha256(URDF.read_bytes()).hexdigest(),
    orientation='平面圖座標：橫軸 y、縱軸 −x（與格局圖相同）'), ensure_ascii=False, indent=1) + '\n')
print('Scene maps and representative trajectory regenerated in thesis style.')
