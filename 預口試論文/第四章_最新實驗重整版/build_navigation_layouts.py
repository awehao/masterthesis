"""Draw the three navigation layouts from the existing formal scene inputs.

This only reads scene files and recorded comparison data; it runs no simulation.
The surrounding thesis workspace is required to regenerate the figure.
"""
from pathlib import Path
import hashlib
import json
import math
import os
import re
import xml.etree.ElementTree as ET

os.environ.setdefault('MPLCONFIGDIR', '/tmp/thesis_ch4_mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon
from matplotlib.text import Text
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'evaluation/experiments').is_dir())
OUT = HERE / 'figsrc/ch04'
OUT.mkdir(parents=True, exist_ok=True)
font = ROOT / '預口試論文/overleaf/fonts/kaiu.ttf'
font_manager.fontManager.addfont(font)
family = font_manager.FontProperties(fname=font).get_name()
plt.rcParams.update({
    'font.family': [family, 'DejaVu Sans'], 'font.size': 14,
    'axes.unicode_minus': False, 'svg.fonttype': 'path', 'pdf.fonttype': 42,
    'savefig.facecolor': 'white', 'axes.spines.top': False,
    'axes.spines.right': False,
})
COL = {'known': '#50545a', 'unknown': '#b45242', 'route': '#245b88',
       'encounter': '#28745c', 'background': '#92989e', 'goal': '#b27926'}
snapshot = json.loads((HERE / 'data/experiment_snapshot.json').read_text())
sources = []


def load_source(path):
    sources.append({'path': str(path.relative_to(ROOT)),
                    'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    return path.read_text()


def draw_model(ax, model, pose, unknown=False):
    x, y, yaw = pose
    rot = np.array([[math.cos(yaw), -math.sin(yaw)],
                    [math.sin(yaw), math.cos(yaw)]])
    for collision in model.findall('./link/collision'):
        local = list(map(float, collision.findtext('pose', '0 0 0 0 0 0').split()))
        center = np.array([x, y]) + rot @ local[:2]
        angle = yaw + local[5]
        color = COL['unknown'] if unknown else COL['known']
        style = dict(facecolor='#f6dfd9' if unknown else color,
                     edgecolor=color, linewidth=.8 if unknown else .35,
                     hatch='////' if unknown else None, zorder=4)
        size = collision.findtext('./geometry/box/size')
        radius = collision.findtext('./geometry/cylinder/radius')
        if size:
            sx, sy = list(map(float, size.split()))[:2]
            corners = np.array([[-sx/2, -sy/2], [sx/2, -sy/2],
                                [sx/2, sy/2], [-sx/2, sy/2]])
            rotation = np.array([[math.cos(angle), -math.sin(angle)],
                                 [math.sin(angle), math.cos(angle)]])
            ax.add_patch(Polygon(corners @ rotation.T + center, **style))
        elif radius:
            ax.add_patch(Circle(center, float(radius), **style))


def draw_layout(ax, layout, title):
    # One existing final comparison configuration per layout, chosen by its
    # stored index rather than by any controller outcome.
    stem = ROOT / 'evaluation/experiments/n1_scenarios' / (layout + '_crossing_k1')
    scene = yaml.safe_load(load_source(stem.with_suffix('.yaml')))
    meta = json.loads(load_source(stem.with_name(stem.name + '_meta.json')))
    assert any(r['layout'] == layout and r['seed'] == meta['seed']
               for r in snapshot['n1']['runs'])
    xml = load_source(ROOT / 'src/ammr_bringup/worlds' / (layout + '.sdf'))
    world = ET.fromstring(re.sub(r'<!--.*?-->', '', xml, flags=re.S)).find('world')
    models = {m.get('name'): m for m in world.findall('model')}
    for name, model in models.items():
        if name.startswith(('wall', 'known_obs')):
            p = list(map(float, model.findtext('pose', '0 0 0 0 0 0').split()))
            draw_model(ax, model, (p[0], p[1], p[5]))
    for ob in scene['unknown_static']:
        draw_model(ax, models[ob['name']], (ob['x'], ob['y'], ob['yaw']), True)
    roles = {m['name']: m['role'] for m in meta['movers']}
    active = [d for d in scene['dynamic_obstacles'] if d['speed'] > 0]
    assert len(active) == 10
    for d in active:
        encounter = not roles[d['name']].startswith('background')
        color = COL['encounter'] if encounter else COL['background']
        ax.annotate('', xy=d['end'], xytext=d['start'], zorder=3,
                    arrowprops=dict(arrowstyle='<->', color=color,
                                    lw=1.4 if encounter else 1.0,
                                    mutation_scale=9, shrinkA=0, shrinkB=0))
    path = np.array(meta['path'])
    ax.plot(path[:, 0], path[:, 1], '--', color=COL['route'], lw=1.5, zorder=5)
    ax.plot(*meta['start'], 'o', ms=8, mfc=COL['route'], mec='white', mew=1, zorder=6)
    ax.plot(*meta['goal'], '*', ms=13, mfc=COL['goal'], mec='white', mew=.6, zorder=6)
    ax.set(xlim=(-1.5, 18.5), ylim=(-1.5, 18.5), aspect='equal',
           xlabel='世界座標 x（m）', ylabel='世界座標 y（m）')
    ax.set_xticks([0, 5, 10, 15]); ax.set_yticks([0, 5, 10, 15])
    ax.tick_params(labelsize=13)
    ax.set_title(title, fontsize=17, loc='left', pad=10)
    return {'layout': layout, 'title': title,
            'unknown_obstacles': len(scene['unknown_static']),
            'moving_pedestrians': len(active)}


fig, axes = plt.subplots(2, 2, figsize=(8.4, 7.9))
fig.subplots_adjust(left=.09, right=.99, bottom=.075, top=.95, wspace=.29, hspace=.32)
layouts = [('n1_bigarena', '（一）多房間'), ('n1_office', '（二）辦公室走廊'),
           ('n1_warehouse', '（三）倉儲貨架')]
panels = [draw_layout(ax, key, title) for ax, (key, title) in zip(axes.flat, layouts)]
key = axes[1, 1]
key.set_axis_off()
key.text(.02, .96, '圖例', fontsize=18, va='top', transform=key.transAxes)
handles = [
    Patch(fc=COL['known'], label='已知牆體與靜態障礙'),
    Patch(fc='#f6dfd9', ec=COL['unknown'], hatch='////', label='未知靜態障礙'),
    Line2D([], [], color=COL['route'], ls='--', lw=1.5, label='名目導航路線'),
    Line2D([], [], color=COL['encounter'], marker='<', markevery=[0], lw=1.5,
           label='交會行人路段'),
    Line2D([], [], color=COL['background'], marker='<', markevery=[0], lw=1.2,
           label='其他行人路段'),
    Line2D([], [], color=COL['route'], marker='o', ls='none', ms=8, label='起點'),
    Line2D([], [], color=COL['goal'], marker='*', ls='none', ms=12, label='終點'),
]
key.legend(handles=handles, loc='upper left', bbox_to_anchor=(0, .86),
           frameon=False, fontsize=15, labelspacing=.65, handlelength=2.1,
           borderaxespad=0)
fig.canvas.draw()
renderer = fig.canvas.get_renderer()
width, height = fig.canvas.get_width_height()
for artist in fig.findobj(Text):
    if artist.get_visible() and artist.get_text():
        assert not re.search(r'種子|seed|\bN1\b|\bL[123]\b', artist.get_text(), re.I)
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1 and b.x1 <= width+1 and b.y1 <= height+1, artist.get_text()
for ext in ['png', 'pdf', 'svg']:
    fig.savefig(OUT / ('navigation_layouts.' + ext), dpi=320,
                bbox_inches='tight', pad_inches=.08)
plt.close(fig)
report = {'scope': '三種正式導航布局之配置示例；僅讀取既有場景與資料。',
          'panels': panels, 'sources': sources,
          'font': family, 'reader_facing_labels_checked': True,
          'text_within_canvas': True}
(HERE / 'navigation_layouts_sources.json').write_text(
    json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print('Generated navigation_layouts.png, .pdf, and .svg with three layout panels.')
