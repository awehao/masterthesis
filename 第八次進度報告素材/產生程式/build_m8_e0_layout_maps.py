#!/usr/bin/env python3
"""Matched-scale maps of the two actual E0 layouts, with walker routes."""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np
import yaml

import build_m8_method_slides as M
from build_m8_w1_restricted_map import display_xy, polygon_xy


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
SCENES = {
    'A': ROOT / 'evaluation/experiments/20261121_m8_house_r2w3_scene.json',
    'B': ROOT / 'evaluation/experiments/20261129_m8_house_e0b_scene.json',
}
REFERENCE_RUNS = {'A': 321, 'B': 351}
STEM = 'E0_格局A與B_並排地圖_20261130'
INK, BLUE, GREEN = '#263545', '#236D91', '#558873'
WALL, FURNITURE, UNKNOWN = '#535E68', '#E2E6E9', '#A9B0B6'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def draw_map(ax, scene, obstacles, door, drawer, layout, fontsize):
    from matplotlib.patches import FancyArrowPatch, Polygon

    ax.patch.set_alpha(0)
    labels, obstacle_patches = [], []

    def polygon(center, size, yaw=0, color=FURNITURE, edge='#7D8790', lw=.65, z=1):
        patch = Polygon(polygon_xy(center, size, yaw), closed=True,
                        facecolor=color, edgecolor=edge, linewidth=lw, zorder=z)
        ax.add_patch(patch)
        return patch

    for item in scene['walls']:
        polygon(item['c'], item['s'], color=WALL, edge=WALL)
    for item in scene['furniture']:
        is_table = item['name'] == 'coffee_table'
        polygon(item['c'], item['s'], color='#C4D9E4' if is_table else FURNITURE,
                edge=BLUE if is_table else '#7D8790', lw=1.0 if is_table else .65)
    lo, hi = door['wall']['extent_x']
    thickness, gap = door['wall']['thickness'], door['frame_clear_width']
    for a, b in [(lo, -door['wall'].get('hinge_side_recess', 0)), (gap, hi)]:
        polygon([(a + b) / 2, thickness / 2], [b - a, thickness], color=WALL, edge=WALL)
    length, depth = door['leaf']['length'], door['leaf']['thickness']
    polygon([length / 2, depth / 2], [length, depth], color=BLUE, edge=BLUE, lw=1, z=3)
    ax.plot(0, 0, 'o', color=BLUE, markersize=3, zorder=4)

    pose = scene['drawer']['pose']
    a = np.deg2rad(pose[2])
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    for _, center, size in drawer['cabinet']:
        world_center = np.asarray(center[:2]) @ rot.T + np.asarray(pose[:2])
        polygon(world_center, size, pose[2], color='#C4D9E4', edge=BLUE, lw=.7, z=2)
    # Configured drawer pull direction, explicitly distinct from a robot path.
    origin = display_xy(pose[:2])
    direction = display_xy(scene['drawer']['pull_dir'])
    ax.add_patch(FancyArrowPatch(origin + .22 * direction, origin + 1.12 * direction,
                                arrowstyle='-|>', mutation_scale=12,
                                linewidth=1.3, color=BLUE, zorder=4))

    for item in obstacles['static_unknown']:
        obstacle_patches.append(polygon([item['x'], item['y']], item['size'], item['yaw_deg'],
                                        color=UNKNOWN, edge='#68737C', lw=.7, z=2))
    assert len(obstacles['static_unknown']) == 5 and len(obstacles['walkers']) == 4
    for walker in obstacles['walkers']:
        begin, end = display_xy([walker['p0'], walker['p1']])
        assert np.linalg.norm(end - begin) > 2
        ax.add_patch(FancyArrowPatch(begin, end, arrowstyle='<->', mutation_scale=10,
                                    color=GREEN, linewidth=1.05,
                                    linestyle=(0, (4, 3)), shrinkA=0, shrinkB=0, zorder=3))

    def text(x, y, value, color=INK, size=None):
        artist = ax.text(x, y, value, ha='center', va='center', color=color,
                         fontsize=size or fontsize, zorder=7,
                         bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': .8})
        labels.append(artist)
        return artist

    text(-4.2, 3.2, '起始房', size=fontsize + .4)
    text(4.2, .1, '客廳', size=fontsize + .4)
    text(10.25, 1.7, '取物區', size=fontsize + .4)
    table = next(p for p in scene['furniture'] if p['name'] == 'coffee_table')
    table_xy = display_xy(table['c'][:2])
    # Point labels use a leader to keep the registered furniture footprint visible.
    table_text = (table_xy[0] + .5, table_xy[1] - 1.0) if layout == 'A' else (table_xy[0] + .45, table_xy[1] + 1.0)
    labels.append(ax.annotate('茶几', xy=table_xy, xytext=table_text,
                              ha='center', va='center', fontsize=fontsize, color=BLUE,
                              arrowprops={'arrowstyle': '-', 'lw': .8, 'color': BLUE},
                              bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': .8}, zorder=7))
    text(origin[0], origin[1] + 1.65 * direction[1], '抽屜', color=BLUE)
    start = display_xy([scene['start']['pose']['x'], scene['start']['pose']['y']])
    ax.plot(*start, marker='o', mfc='white', mec=BLUE, mew=1.4, ms=6.5, zorder=6)
    text(start[0], start[1] - .75, '起終點', color=BLUE)
    labels.append(ax.annotate('門', xy=(0, -.45), xytext=(1.0, .9),
                              ha='center', va='center', fontsize=fontsize, color=BLUE,
                              arrowprops={'arrowstyle': '-', 'lw': .8, 'color': BLUE},
                              bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': .8}, zorder=7))
    opening = scene['dims']['opening2_x']
    centre = (8.06, -float(np.mean(opening)))
    labels.append(ax.annotate('通道', xy=centre, xytext=(8.9, -1.5 if layout == 'A' else 2.6),
                              ha='center', va='center', fontsize=fontsize, color=INK,
                              arrowprops={'arrowstyle': '-', 'lw': .8, 'color': INK},
                              bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': .8}, zorder=7))

    # Same 2 m scale and limits in both maps; coordinates horizontal y, vertical -x.
    ax.plot([-6.7, -4.7], [-5.65, -5.65], color=INK, linewidth=1.4, clip_on=False)
    ax.plot([-6.7, -6.7], [-5.55, -5.75], color=INK, linewidth=1)
    ax.plot([-4.7, -4.7], [-5.55, -5.75], color=INK, linewidth=1)
    labels.append(ax.text(-5.7, -6.0, '2 m', ha='center', va='center', fontsize=fontsize - 1, color=INK))
    ax.set_xlim(-7.5, 13.0)
    ax.set_ylim(-6.4, 5.65)
    ax.set_aspect('equal')
    ax.set_axis_off()
    ax.set_title(f'格局 {layout}', fontsize=fontsize + 3, pad=10)
    return labels, obstacle_patches


def save_maps(plt, items, selected_layouts):
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    paired = len(selected_layouts) == 2
    stem = STEM if paired else f'E0_格局{selected_layouts[0]}_配置地圖_20261130'
    fig = plt.figure(figsize=(14.2, 5.7) if paired else (9.8, 6.8))
    fig.patch.set_alpha(0)
    labels, axes = [], []
    for i, layout in enumerate(selected_layouts):
        position = [.025 + i * .50, .21, .45, .65] if paired else [.035, .20, .93, .65]
        ax = fig.add_axes(position)
        axes.append(ax)
        scene, obstacles, door, drawer = items[layout]
        text_artists, _ = draw_map(ax, scene, obstacles, door, drawer, layout, 10.7 if paired else 12)
        labels += text_artists + [ax.title]
    handles = [
        Patch(facecolor=WALL, label='牆體'),
        Patch(facecolor=FURNITURE, edgecolor='#7D8790', label='家具'),
        Patch(facecolor=UNKNOWN, edgecolor='#68737C', label='靜態障礙物'),
        Line2D([], [], color=GREEN, linestyle=(0, (4, 3)), lw=1.2, label='行人往返路線'),
        Line2D([], [], color=BLUE, marker='o', mfc='white', linestyle='none', label='起終點'),
    ]
    legend = fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.5, .995),
                        ncol=5, frameon=False, fontsize=10.7 if paired else 10.5,
                        handlelength=1.7, columnspacing=1.6)
    notes = [
        fig.text(.5, .125, '依 E0 實際場景配置繪製，兩圖同尺度；綠色虛線對應有行人條件，藍色箭頭表示抽屜拉開方向。'
                 if paired else '綠色虛線對應有行人條件；藍色箭頭表示抽屜拉開方向。',
                 ha='center', va='center', fontsize=10, color='#65707A'),
        fig.text(.5, .065, '門扇以關閉位置示意；格局 B 為實驗採用的調整後配置。'
                 if paired or selected_layouts[0] == 'B' else '門扇以關閉位置示意；幾何配置依 E0 實驗場景登錄繪製。',
                 ha='center', va='center', fontsize=10, color='#65707A'),
    ]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in labels + notes + [legend]:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, (artist, b)
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    for ax in axes:
        assert not legend.get_window_extent(renderer).overlaps(ax.title.get_window_extent(renderer))
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{stem}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    print(OUT / f'{stem}.png')
    return stem


def main():
    items, sources = {}, []
    version_matches = {}
    for layout, path in SCENES.items():
        scene = json.loads(path.read_text())
        obs_path = ROOT / scene['obstacles']['path']
        door_path = ROOT / scene['door']['asset']
        drawer_path = ROOT / scene['drawer']['asset']
        assert digest(obs_path) == scene['obstacles']['sha256']
        assert digest(door_path) == scene['door']['sha256']
        assert digest(drawer_path) == scene['drawer']['sha256']
        versions_path = ROOT / f'evaluation/runs/m8house_d2_unified_{REFERENCE_RUNS[layout]}/versions.sha256'
        versions = {}
        for line in versions_path.read_text().splitlines():
            parts = line.split(maxsplit=1)
            if len(parts) == 2:
                versions[parts[1].lstrip('*')] = parts[0]
        for checked in [path, obs_path]:
            rel = str(checked.relative_to(ROOT))
            assert versions[rel] == digest(checked)
        version_matches[layout] = REFERENCE_RUNS[layout]
        sources += [path, obs_path, door_path, drawer_path, versions_path]
        items[layout] = (scene, json.loads(obs_path.read_text()),
                         yaml.safe_load(door_path.read_text()), yaml.safe_load(drawer_path.read_text()))
    assert items['A'][0]['dims']['opening2_x'] == [-1.0, 1.0]
    assert items['B'][0]['dims']['opening2_x'] == [-2.0, 0.0]
    assert np.allclose(items['A'][0]['drawer']['pull_dir'], -np.array(items['B'][0]['drawer']['pull_dir']))
    before = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    plt = M.setup_rendering()
    stems = [save_maps(plt, items, layouts) for layouts in [['A', 'B'], ['A'], ['B']]]
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in sources}
    provenance = {
        'source_hashes': before, 'scene_versions_match_runs': version_matches,
        'plot_coordinates': ['world_y', '-world_x'], 'matched_map_limits': [[-7.5, 13], [-6.4, 5.65]],
        'layout_A': 'Original r2w3; not the W1 restricted-box variant.',
        'layout_B': 'Actual E0 B v2 with connecting opening world x in [-2,0]; no use of the discarded v1 opening [1,3].',
        'walkers': 'Four configured round-trip centre routes per layout, only applicable to traffic W; not measured robot trajectories or simultaneous positions.',
        'drawer_arrows': 'Registered pull direction, not a robot trajectory or executable reference.',
        'footprints': 'Registered nominal walls, furniture, rotated unknown boxes and cabinet component geometry.',
        'scope': 'Scene explanation map, not the prior occupancy map or inferred real-time observations; unknown obstacle truth is shown for visualization only.',
        'source_unchanged': True,
    }
    for stem in stems:
        (OUT / f'{stem}_來源.json').write_text(json.dumps(provenance, ensure_ascii=False, indent=2))
    print('Both registered scene hashes match completed E0 runs; same map scale, five static obstacles and four walker routes per layout.')


if __name__ == '__main__':
    main()
