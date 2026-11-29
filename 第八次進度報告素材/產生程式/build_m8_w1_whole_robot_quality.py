#!/usr/bin/env python3
"""Whole-mission terminal outcomes for the W1 moving-operation cohort."""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
COHORT = OUT / 'W1_移動中與嚴格停車_任務時間比較_20261129_來源.json'
SOURCE = ROOT / 'evaluation/results/w1/w1_summary.json'
STEM = 'W1_移動中操作_整機任務完成品質_20261129'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    cohort = json.loads(COHORT.read_text())
    assert digest(SOURCE) == cohort['source_sha256']
    data = json.loads(SOURCE.read_text())
    rows_by_id = {r['run']: r for r in data['runs']}
    selected = {space: cohort['results'][space]['selected_run_ids']['M'] for space in ['N', 'C']}
    sources = [SOURCE, COHORT]
    for ids in selected.values():
        assert len(ids) == 10
        for run in ids:
            folder = ROOT / f'evaluation/runs/m8house_d2_unified_{run}'
            sources += [folder / 'result.json', folder / 'log.npz']
    before = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    records = []
    for space, ids in selected.items():
        for seed, run in enumerate(ids, start=1):
            row = rows_by_id[run]
            assert (row['strategy'], row['space'], row['seed'], row['verdict']) == ('M', space, seed, 'OK')
            folder = ROOT / f'evaluation/runs/m8house_d2_unified_{run}'
            result = json.loads((folder / 'result.json').read_text())
            assert result['supervisor_done'] and result['walkers'] is None
            assert len(result['bin']['end']) == 2
            assert all(r['in_bin'] for r in result['bin']['end'])
            with np.load(folder / 'log.npz') as archive:
                cols = {str(v): i for i, v in enumerate(archive['cols'])}
                last = archive['L'][-1].copy()
            end_xy = last[[cols['q0'], cols['q1']]]
            start_xy = np.asarray(result['readback']['start_base'][:2], float)
            drawer_last = result['drawer']['log'][-1]
            record = {
                'run': run, 'space': space, 'seed': seed,
                'base_record_end_sim_s': float(last[cols['t']]),
                'drawer_record_end_sim_s': float(drawer_last[0]),
                'return_distance_cm': float(np.linalg.norm(end_xy - start_xy) * 100),
                'final_door_angle_deg': float(last[cols['door_deg']]),
                'final_drawer_opening_mm': float(drawer_last[1] * 1000),
                'cylinder_in_bin': next(r['in_bin'] for r in result['bin']['end'] if r['obj'] == '/World/cyl'),
                'pen_in_bin': next(r['in_bin'] for r in result['bin']['end'] if r['obj'] == '/World/marker_proxy'),
            }
            records.append(record)
    fields = ['return_distance_cm', 'final_door_angle_deg', 'final_drawer_opening_mm']
    stats = {}
    for space in ['N', 'C']:
        group = [r for r in records if r['space'] == space]
        stats[space] = {}
        for field in fields:
            values = np.array([r[field] for r in group])
            assert len(values) == 10 and np.isfinite(values).all()
            stats[space][field] = {
                'n': len(values), 'mean': float(values.mean()),
                'min': float(values.min()), 'max': float(values.max()),
            }

    plt = M.setup_rendering()
    fig = plt.figure(figsize=(11.8, 5.6))
    fig.patch.set_alpha(0)
    axes, text_artists = [], []
    panels = [
        ('return_distance_cm', '（a）返回起點', '底盤終點至起點距離（cm）', 32, [0, 10, 20, 30], '.1f'),
        ('final_door_angle_deg', '（b）門關閉後角度', '門扇角度（°）', 3.1, [0, 1, 2, 3], '.2f'),
        ('final_drawer_opening_mm', '（c）抽屜剩餘開度', '抽屜開度（mm）', 15.5, [0, 5, 10, 15], '.1f'),
    ]
    blue, ink, orange = '#236D91', '#263545', '#BA6B38'
    for i, (field, title, ylabel, ymax, yticks, fmt) in enumerate(panels):
        ax = fig.add_axes([.065 + i * .325, .28, .245, .61])
        axes.append(ax)
        ax.patch.set_alpha(0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#DCE1E6', linewidth=.65)
        for j, space in enumerate(['N', 'C']):
            group = [r for r in records if r['space'] == space]
            values = np.array([r[field] for r in group])
            xp = j + np.linspace(-.15, .15, len(group))
            colors = [orange if field == 'final_drawer_opening_mm' and value > 10 else blue
                      for value in values]
            ax.scatter(xp, values, s=31, c=colors, alpha=.85, zorder=3)
            mean = float(values.mean())
            ax.plot([j - .25, j + .25], [mean, mean], color=ink, linewidth=1.6, zorder=4)
            text_artists.append(ax.text(j, ymax * .96, f'平均 {mean:{fmt}}',
                                        ha='center', va='top', fontsize=11.5, color=blue))
            if field == 'final_drawer_opening_mm':
                for k, record in enumerate(group):
                    if record[field] > 10:
                        text_artists.append(ax.annotate(
                            f"第 {record['run']} 趟：{record[field]:.1f} mm",
                            xy=(xp[k], values[k]), xytext=(.25, 9.2),
                            ha='center', va='center', fontsize=10, color=orange,
                            arrowprops={'arrowstyle': '-', 'color': orange, 'lw': .9}))
        ax.set_xlim(-.55, 1.55)
        ax.set_ylim(0, ymax)
        ax.set_xticks([0, 1], ['一般空間', '受限空間'])
        ax.set_yticks(yticks)
        ax.tick_params(labelsize=10.5)
        ax.set_ylabel(ylabel, fontsize=11)
        ax.set_title(title, fontsize=14, pad=13)
    note_texts = [
        '沿用前頁移動中操作首次成功紀錄：一般與受限空間各 10 趟；20 趟中圓柱與筆均留在收納盒內。',
        '每點為 1 趟，橫線為組平均；數值取紀錄結束時的模擬真值，並非全程追蹤誤差。',
        '圖示成功趟的完成品質，不代表整批成功率；本批次無行人，抓持採理想連接（FixedJoint）。',
    ]
    notes = [fig.text(.5, ypos, content, ha='center', va='center', fontsize=9.5, color='#65707A')
             for ypos, content in zip([.135, .085, .035], note_texts)]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for ax in axes:
        text_artists += [ax.title, ax.yaxis.label] + ax.get_xticklabels() + ax.get_yticklabels()
    for artist in text_artists + notes:
        bounds = artist.get_window_extent(renderer)
        assert bounds.x0 >= -1 and bounds.y0 >= -1, (artist, bounds)
        assert bounds.x1 <= fig.bbox.x1 + 1 and bounds.y1 <= fig.bbox.y1 + 1, (artist, bounds)
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in sources}
    output = {
        'source_hashes': before, 'records': records, 'statistics': stats,
        'selection': 'Same 20 first-success moving-operation runs as the previous W1 time comparison; 10 seeds per space.',
        'endpoint_definition': 'Final recorded base/door state in log.npz and final drawer readback in result.json; both bin end flags true.',
        'interpretation': 'Terminal task outcomes, not time-series tracking errors, object localization accuracy, first-attempt success rate or unseen-layout reliability.',
        'scope': 'Isaac simulated complete residential task, no walkers, ideal FixedJoint grasp; common controller and registered geometry.',
        'source_unchanged': True,
    }
    (OUT / f'{STEM}_來源.json').write_text(json.dumps(output, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print(json.dumps(stats, ensure_ascii=False))
    print('Same 20 successful moving-operation records; both objects in bin; source hashes and drawing bounds verified.')


if __name__ == '__main__':
    main()
