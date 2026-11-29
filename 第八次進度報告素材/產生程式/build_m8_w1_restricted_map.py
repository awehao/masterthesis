#!/usr/bin/env python3
"""Plot W1's registered restricted layout, including all static obstacles."""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np
import yaml

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'evaluation/experiments/20261128_m8_house_r2w3c_scene.json'
NORMAL = ROOT / 'evaluation/experiments/20261121_m8_house_r2w3_scene.json'
RUNNER = ROOT / 'evaluation/run_w1.sh'
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = 'W1_受限空間配置地圖_20261129'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def display_xy(points):
    p = np.asarray(points, dtype=float)
    return np.stack([p[..., 1], -p[..., 0]], axis=-1)


def polygon_xy(center, size, yaw_deg=0):
    half = np.asarray(size[:2], dtype=float) / 2
    local = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half
    a = np.deg2rad(yaw_deg)
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return display_xy(local @ rot.T + np.asarray(center[:2], dtype=float))


def main():
    scene, normal = read(SCENE), read(NORMAL)
    obstacles_path = ROOT / scene['obstacles']['path']
    normal_obstacles_path = ROOT / normal['obstacles']['path']
    door_path = ROOT / scene['door']['asset']
    drawer_path = ROOT / scene['drawer']['asset']
    sources = [SCENE, NORMAL, obstacles_path, normal_obstacles_path, door_path, drawer_path, RUNNER]
    before = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    assert digest(obstacles_path) == scene['obstacles']['sha256']
    assert digest(door_path) == scene['door']['sha256']
    assert digest(drawer_path) == scene['drawer']['sha256']
    for key in ['walls', 'furniture', 'door', 'drawer', 'start']:
        assert scene[key] == normal[key], key
    obstacles = read(obstacles_path)
    normal_obstacles = read(normal_obstacles_path)
    old = normal_obstacles['static_unknown']
    added = [p for p in obstacles['static_unknown'] if p['name'].startswith('unknown_c')]
    assert len(old) == 5 and len(added) == 6
    assert all(p in obstacles['static_unknown'] for p in old)
    assert all(p['size'] == [.4, .4, .5] for p in added)
    assert 'D2_WALKERS=0' in RUNNER.read_text()
    door = yaml.safe_load(door_path.read_text())
    drawer = yaml.safe_load(drawer_path.read_text())

    plt = M.setup_rendering()
    from matplotlib.patches import Polygon, Rectangle
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    fig, ax = plt.subplots(figsize=(11.8, 7.2))
    fig.patch.set_alpha(0)
    ax.patch.set_alpha(0)
    ink, blue = '#263545', '#236D91'
    orange, orange_edge = '#E3A06B', '#AD5C27'
    labels = []
    ax.add_patch(Rectangle((-7, -5), 19.5, 10, facecolor='#FCFCFD',
                           edgecolor='none', zorder=-2))

    def footprint(item, fill, edge='#7D8790', zorder=1):
        verts = polygon_xy(item['c'], item['s'])
        ax.add_patch(Polygon(verts, closed=True, facecolor=fill,
                             edgecolor=edge, linewidth=.65, zorder=zorder))

    for item in scene['walls']:
        footprint(item, '#535E68', '#535E68')
    for item in scene['furniture']:
        footprint(item, '#E2E6E9')
    lo, hi = door['wall']['extent_x']
    gap, thickness = door['frame_clear_width'], door['wall']['thickness']
    for a, b in [(lo, -door['wall'].get('hinge_side_recess', 0)), (gap, hi)]:
        footprint({'c': [(a + b) / 2, thickness / 2, 0],
                   's': [b - a, thickness, 0]}, '#535E68', '#535E68')
    # The closed door leaf is shown at its nominal configuration.
    length, depth = door['leaf']['length'], door['leaf']['thickness']
    ax.add_patch(Polygon(polygon_xy([length / 2, depth / 2], [length, depth]),
                         closed=True, facecolor=blue, edgecolor=blue, linewidth=1, zorder=3))
    ax.plot(0, 0, 'o', color=blue, markersize=3.5, zorder=4)

    # Use the registered cabinet transform and actual cabinet component sizes.
    pose = scene['drawer']['pose']
    angle = np.deg2rad(pose[2])
    rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    for _, center, size in drawer['cabinet']:
        xy = np.asarray(center[:2]) @ rot.T + np.asarray(pose[:2])
        verts = polygon_xy(xy, size, pose[2])
        ax.add_patch(Polygon(verts, closed=True, facecolor='#A9BDC8',
                             edgecolor=blue, linewidth=.65, zorder=2))

    obstacle_patches = []
    for item in obstacles['static_unknown']:
        is_added = item in added
        verts = polygon_xy([item['x'], item['y']], item['size'], item['yaw_deg'])
        patch = Polygon(verts, closed=True,
                        facecolor=orange if is_added else '#A9B0B6',
                        edgecolor=orange_edge if is_added else '#68737C',
                        linewidth=1.2 if is_added else .7, zorder=4 if is_added else 2)
        ax.add_patch(patch)
        obstacle_patches.append(patch)

    def text(x, y, label, color=ink, fontsize=11.5):
        artist = ax.text(x, y, label, ha='center', va='center', color=color,
                         fontsize=fontsize, zorder=7,
                         bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .93, 'pad': 1.4})
        labels.append(artist)
        return artist

    room_labels = [text(-4.0, 3.35, '起始房', fontsize=13),
                   text(5.0, 3.3, '客廳／通行區', fontsize=13),
                   text(10.3, .6, '取物區', fontsize=13)]
    text(-5.9, 1.0, '床', fontsize=10.5)
    text(4.2, -4.3, '沙發', fontsize=10.5)
    text(4.2, -2.2, '茶几', color=blue, fontsize=11)
    text(10.3, 4.35, '抽屜櫃', color=blue, fontsize=11)
    start = display_xy([scene['start']['pose']['x'], scene['start']['pose']['y']])
    ax.plot(*start, marker='o', mfc='white', mec=blue, mew=1.6, ms=8, zorder=6)
    text(start[0], start[1] - .53, '起終點', color=blue)
    labels.append(ax.annotate('通行門', xy=(0, -.45), xytext=(.95, .8),
                              ha='center', va='center', color=blue, fontsize=11.5,
                              arrowprops={'arrowstyle': '-', 'color': blue, 'lw': .9},
                              bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .94, 'pad': 1},
                              zorder=7))

    # Both boxes in each zone receive a leader line, avoiding invented paths.
    groups = [
        ('門旁新增方盒', (-3.0, -.1), ['unknown_c5', 'unknown_c6']),
        ('茶几旁新增方盒', (4.2, .65), ['unknown_c1', 'unknown_c2']),
        ('抽屜前新增方盒', (10.3, 2.1), ['unknown_c3', 'unknown_c4']),
    ]
    by_name = {p['name']: p for p in added}
    for label, text_pos, names in groups:
        for name in names:
            item = by_name[name]
            point = display_xy([item['x'], item['y']])
            ax.annotate('', xy=point, xytext=text_pos,
                        arrowprops={'arrowstyle': '-', 'color': orange_edge,
                                    'lw': .9, 'shrinkA': 8, 'shrinkB': 7}, zorder=3)
        text(*text_pos, label, color=orange_edge, fontsize=11.5)

    ax.set_aspect('equal')
    ax.set_xlim(-7.5, 13.0)
    ax.set_ylim(-5.55, 5.55)
    ax.set_xlabel('y（m）', fontsize=11.5)
    ax.set_ylabel('−x（m）', fontsize=11.5)
    ax.spines[['top', 'right']].set_visible(False)
    ax.tick_params(labelsize=10.5)
    heading = fig.suptitle('受限空間配置（W1）', fontsize=17, y=.98)
    legend = ax.legend(handles=[
        Patch(facecolor='#535E68', label='牆體'),
        Patch(facecolor='#E2E6E9', edgecolor='#7D8790', label='家具'),
        Patch(facecolor='#A9B0B6', edgecolor='#68737C', label='既有障礙物'),
        Patch(facecolor=orange, edgecolor=orange_edge, label='新增方盒（6 個）'),
    ], loc='lower center', bbox_to_anchor=(.5, 1.025), ncol=4,
        frameon=False, fontsize=11, columnspacing=1.6, borderaxespad=0)
    note = fig.text(.5, .032, '新增方盒尺寸：0.4 × 0.4 × 0.5 m｜W1 比較條件：無行人｜門扇以關閉位置示意',
                    ha='center', va='center', fontsize=10, color='#65707A')
    fig.tight_layout(rect=[0, .065, 1, .95])
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in labels + [heading, legend, note, ax.xaxis.label, ax.yaxis.label]:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, (artist, b)
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    assert not legend.get_window_extent(renderer).overlaps(heading.get_window_extent(renderer))
    for label in room_labels:
        for patch in obstacle_patches:
            assert not label.get_window_extent(renderer).overlaps(patch.get_window_extent(renderer))
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in sources}
    (OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source_hashes': before,
        'layout': 'W1 C: registered r2w3c; nominal layout coordinates, not a trajectory or sensor map.',
        'plot_coordinates': ['world_y', '-world_x'],
        'matches_normal_scene': ['walls', 'furniture', 'door', 'drawer', 'start'],
        'existing_static_obstacles': old, 'added_static_obstacles': added,
        'static_obstacle_count': len(obstacles['static_unknown']),
        'walkers': 'Not drawn: W1 launcher sets D2_WALKERS=0.',
        'drawer': 'Nominal registered pose and cabinet components from the registered YAML asset.',
        'door': 'Nominal closed leaf; no dynamic state or operation trajectory implied.',
        'measurement': 'No passage-width claim; box size comes directly from the obstacle file.',
        'obstacle_map_scope': 'These unknown obstacles are shown for experiment explanation; they are excluded from the prior static map.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print('6 added and 5 existing obstacles; registered geometry and source hashes verified.')


if __name__ == '__main__':
    main()
