#!/usr/bin/env python3
"""Plot run 173's base trajectory and the four recorded walker routes.

Walker route endpoints come from this run's logged positions over the same
mission interval as the base trajectory. Double arrows are used only after
checking that each route is straight and was traversed in both directions.
"""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np
import yaml

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / 'evaluation/runs/m8house_d2_unified_173'
CASE = ROOT / '預口試論文/overleaf/figsrc/ch04/residential_task_validation_data.json'
SCENE = ROOT / 'evaluation/experiments/20261121_m8_house_r2w3_scene.json'
DOOR = ROOT / 'src/my_omnibot_description/config/door_local_v3.yaml'
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = '第173趟_住宅任務與動態障礙物路線_20261129'
SOURCES = [RUN / 'log.npz', RUN / 'result.json', RUN / 'versions.sha256',
           CASE, SCENE, DOOR]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def display_xy(world_xy):
    """Same top view as the existing report: horizontal y, vertical -x."""
    xy = np.asarray(world_xy, float)
    return np.stack([xy[..., 1], -xy[..., 0]], axis=-1)


def main():
    before = {str(p.relative_to(ROOT)): digest(p) for p in SOURCES}
    versions = {}
    for line in (RUN / 'versions.sha256').read_text().splitlines():
        pieces = line.split(maxsplit=1)
        if len(pieces) == 2:
            versions[pieces[1].lstrip('*')] = pieces[0]
    for path in [SCENE, DOOR]:
        assert digest(path) == versions[str(path.relative_to(ROOT))], path

    result, case, scene = read(RUN / 'result.json'), read(CASE), read(SCENE)
    door = yaml.safe_load(DOOR.read_text())
    assert case['representative_run'] == 173
    t0 = float(case['mission']['takeover_sim_s'])
    t1 = float(case['mission']['world_end_sim_s'])
    with np.load(RUN / 'log.npz') as z:
        log = z['L'].copy()
        columns = {str(name): i for i, name in enumerate(z['cols'])}
    t = log[:, columns['t']]
    keep = (t >= t0) & (t <= t1 + 1e-5)
    robot_world = log[keep][:, [columns['q0'], columns['q1']]]
    robot_xy = display_xy(robot_world)
    assert len(robot_xy) > 30000 and np.isfinite(robot_xy).all()
    draw_idx = np.unique(np.r_[np.arange(0, len(robot_xy), 10), len(robot_xy) - 1])

    walkers = result['walkers']
    names = walkers['names']
    wlog = np.asarray(walkers['log'], float)
    assert names == ['walker_b1', 'walker_l1', 'walker_l2', 'walker_r1']
    assert wlog.shape[1] == 1 + 2 * len(names)
    wk = (wlog[:, 0] >= t0) & (wlog[:, 0] <= t1 + 1e-5)
    wtime = wlog[wk, 0]
    assert len(wtime) > 3000 and np.all(np.diff(wtime) > 0)

    plt = M.setup_rendering()
    from matplotlib.lines import Line2D
    from matplotlib.patches import FancyArrowPatch, Rectangle

    fig, ax = plt.subplots(figsize=(10.8, 6.7))
    fig.patch.set_alpha(0)
    ax.patch.set_alpha(0)
    ink, robot_color = '#263545', '#236D91'
    colors = ['#D55E00', '#009E73', '#AA5A9D', '#A48000']

    def footprint(item, fill):
        c, s = item['c'], item['s']
        ax.add_patch(Rectangle(
            (c[1] - s[1] / 2, -c[0] - s[0] / 2), s[1], s[0],
            facecolor=fill, edgecolor='#78818A', linewidth=.55, zorder=0))

    for item in scene['walls']:
        footprint(item, '#535E68')
    for item in scene['furniture']:
        footprint(item, '#E1E5E8')
    lo, hi = door['wall']['extent_x']
    gap = door['frame_clear_width']
    thickness = door['wall']['thickness']
    for a, b in [(lo, -door['wall'].get('hinge_side_recess', 0.0)), (gap, hi)]:
        footprint({'c': [(a + b) / 2, thickness / 2, 0],
                   's': [b - a, thickness, 0]}, '#535E68')
    drawer = result['drawer']['pose_true']
    ax.add_patch(Rectangle((drawer[1] - .2875, -drawer[0] - .15), .575, .30,
                           facecolor='#A5B9C5', edgecolor=ink,
                           linewidth=.8, zorder=1))

    routes = []
    labels = []
    handles = [Line2D([], [], color=robot_color, linewidth=2.0, label='底盤軌跡')]
    for i, (name, color) in enumerate(zip(names, colors)):
        world = wlog[wk, 1 + 2 * i:3 + 2 * i]
        xy = display_xy(world)
        # All four logged routes are straight; verify before summarising them.
        centre = xy.mean(axis=0)
        _, _, vh = np.linalg.svd(xy - centre, full_matrices=False)
        direction = vh[0]
        if direction[1] < 0:
            direction = -direction
        progress = (xy - centre) @ direction
        residual = xy - (centre + progress[:, None] * direction)
        assert float(np.abs(residual).max()) < 1e-7, name
        speed_sign = np.diff(progress)
        assert np.any(speed_sign > 1e-4) and np.any(speed_sign < -1e-4), name
        a = centre + progress.min() * direction
        b = centre + progress.max() * direction
        assert np.linalg.norm(b - a) > 4.0
        assert np.isclose(a[0], b[0], atol=1e-7)
        ax.add_patch(FancyArrowPatch(
            tuple(a), tuple(b), arrowstyle='<->', mutation_scale=14,
            linestyle=(0, (4.0, 3.0)), linewidth=1.65, color=color,
            shrinkA=0, shrinkB=0, zorder=2))
        labels.append(ax.text(
            b[0], b[1] + .24, f'P{i + 1}', color=color, fontsize=12.5,
            weight='bold', ha='center', va='bottom', zorder=6,
            bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .94, 'pad': 1}))
        handles.append(Line2D([], [], color=color, linewidth=1.65,
                              linestyle=(0, (4.0, 3.0)), label=f'行人 P{i + 1}'))
        routes.append({
            'id': f'P{i + 1}', 'name': name, 'color': color,
            'samples': len(world), 'world_xy_min': world.min(axis=0).tolist(),
            'world_xy_max': world.max(axis=0).tolist(),
            'plot_endpoints': [a.tolist(), b.tolist()],
            'both_directions_observed': True,
            'max_straight_line_residual_m': float(np.abs(residual).max()),
        })

    ax.plot(robot_xy[draw_idx, 0], robot_xy[draw_idx, 1],
            color='white', linewidth=3.4, zorder=3)
    ax.plot(robot_xy[draw_idx, 0], robot_xy[draw_idx, 1],
            color=robot_color, linewidth=1.75, zorder=4)
    ax.plot(*robot_xy[0], marker='o', mfc='white', mec=robot_color,
            mew=1.4, ms=7.8, zorder=5)
    ax.plot(*robot_xy[-1], marker='s', mfc=robot_color, mec='white',
            mew=.6, ms=4.6, zorder=6)
    for text, pos in [('起終點', (-4.35, -2.35)), ('通行門', (-.95, 1.30)),
                      ('茶几', (4.50, -3.30)), ('抽屜', (9.95, 3.45))]:
        labels.append(ax.text(
            *pos, text, color=ink, ha='center', va='center', fontsize=12.5,
            bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .94, 'pad': 1},
            zorder=7))
    ax.set_aspect('equal')
    ax.set_xlim(-7.4, 13.0)
    ax.set_ylim(-5.5, 5.5)
    ax.set_xlabel('世界座標 y（m）', fontsize=12)
    ax.set_ylabel('負世界座標 x（m）', fontsize=12)
    heading = fig.suptitle('住宅任務軌跡與動態障礙物路線', fontsize=16, y=.985)
    legend = ax.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, 1.015),
                       ncol=5, frameon=False, fontsize=11, handlelength=2.1,
                       columnspacing=1.7, borderaxespad=0)
    ax.spines[['top', 'right']].set_visible(False)
    ax.tick_params(labelsize=11)
    footnote = fig.text(
        .5, .025, '第173趟｜35.26–370.55 s（模擬時間）｜雙向箭頭表示行人往返路線',
        ha='center', va='center', fontsize=10.5, color='#616C76')
    fig.tight_layout(rect=[0, .06, 1, .96])
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in labels + [legend, footnote, heading, ax.xaxis.label, ax.yaxis.label]:
        bounds = artist.get_window_extent(renderer)
        description = artist.get_text() if hasattr(artist, 'get_text') else type(artist).__name__
        assert bounds.x0 >= -1 and bounds.y0 >= -1, (description, bounds.bounds)
        assert bounds.x1 <= fig.bbox.x1 + 1 and bounds.y1 <= fig.bbox.y1 + 1, (
            description, bounds.bounds, fig.bbox.bounds)

    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in SOURCES}
    (OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'run': 173, 'source_hashes': before,
        'mission_interval_sim_s': [t0, t1],
        'walker_sample_interval_sim_s': [float(wtime[0]), float(wtime[-1])],
        'plot_coordinates': ['world_y', '-world_x'],
        'walker_source': 'result.json walkers.log: simulator-recorded world xy, every 10 physical steps.',
        'walker_routes': routes,
        'base_samples': len(robot_xy), 'base_plotted_samples': len(draw_idx),
        'static_background': 'Registered r2w3 known walls/furniture, door-wall geometry and measured drawer pose.',
        'interpretation': 'Full-interval route overlay, not simultaneous poses; spatial crossings do not imply simultaneous encounters.',
        'scope': 'Centre paths, not obstacle footprints or clearance evaluation; unknown boxes and time-varying door poses are not shown.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print('Four recorded straight routes; both directions checked; labels and source hashes passed.')


if __name__ == '__main__':
    main()
