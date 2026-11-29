#!/usr/bin/env python3
"""Export a readable N1 r2 navigation comparison with scenario disclosure."""
import csv
import hashlib
import json
import os
from collections import Counter
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / '第八次進度報告素材/資料/N1_導航外部基線_正式結果_r2.json'
CSV = ROOT / '第八次進度報告素材/資料/N1_導航外部基線_逐趟_r2.csv'
R1 = ROOT / '第八次進度報告素材/資料/N1_導航外部基線_正式結果.json'
ROUTES = ROOT / 'evaluation/results/plan1127/n1_r2_routes.txt'
SPEC = ROOT / '第八次進度報告素材/規格/N1_導航外部基線_正式結果_r2.md'
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = 'N1_動態障礙導航_到達與安全層介入_20261129'
METHODS = ['gmpc_scan', 'mppi', 'dwb', 'rpp']


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def key(row):
    return row['layout'], row['cond'], int(row['seed']), row['method']


def main():
    paths = [SOURCE, CSV, R1, ROUTES, SPEC]
    before = {str(p.relative_to(ROOT)): digest(p) for p in paths}
    data = json.loads(SOURCE.read_text())
    rows, summary = data['runs'], data['summary']
    with CSV.open() as f:
        csv_rows = {key(r): r for r in csv.DictReader(f)}
    assert len(rows) == len(csv_rows) == 240
    assert len({key(r) for r in rows}) == 240
    reference_routes = None
    results = {}
    for method in METHODS:
        group = [r for r in rows if r['method'] == method]
        routes = {(r['layout'], r['cond'], r['seed']) for r in group}
        assert len(group) == len(routes) == 60
        assert set(Counter(r['layout'] for r in group).values()) == {20}
        assert all(r['cond'] == 'crossing' for r in group)
        assert all({r['seed'] for r in group if r['layout'] == layout} == set(range(1, 21))
                   for layout in {r['layout'] for r in group})
        if reference_routes is None:
            reference_routes = routes
        assert routes == reference_routes
        for row in group:
            assert row['clean'] == (row['success'] and row['n_coll'] == 0)
            other = csv_rows[key(row)]
            assert row['success'] == (other['success'] == 'True')
            assert row['clean'] == (other['clean'] == 'True')
            assert row['n_coll'] == int(other['n_coll'])
            assert np.isclose(row['shield_ratio'], float(other['shield_ratio']))
        stats = summary[f'all|{method}']
        success, clean = sum(r['success'] for r in group), sum(r['clean'] for r in group)
        shield = float(np.mean([r['shield_ratio'] for r in group]))
        assert success == stats['success'] and clean == stats['clean']
        assert abs(shield - stats['shield_ratio_mean']) <= .00051
        results[method] = {
            'n': len(group), 'success': success, 'clean': clean,
            'shield_mean_ratio': shield, 'shield_mean_percent': 100 * shield,
            'success_percent': success / 60 * 100, 'clean_percent': clean / 60 * 100,
        }
    revised_routes = set(ROUTES.read_text().split())
    r1 = json.loads(R1.read_text())
    originally_failed = {f"{r['layout']}:{r['seed']}" for r in r1['runs']
                         if r['method'] == 'gmpc_scan' and not r['success']}
    assert revised_routes == originally_failed and len(revised_routes) == 15

    plt = M.setup_rendering()
    fig = plt.figure(figsize=(11.8, 5.6))
    fig.patch.set_alpha(0)
    left = fig.add_axes([.065, .30, .46, .60])
    right = fig.add_axes([.655, .30, .315, .60])
    blue, grey, ink = '#236D91', '#AAB4BC', '#263545'
    artists = []
    for ax in [left, right]:
        ax.patch.set_alpha(0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#DCE1E6', linewidth=.65)
        ax.tick_params(labelsize=11)
    x = np.arange(4)
    for offset, field, label, color in [
            (-.18, 'success', '到達', grey), (.18, 'clean', '零碰撞到達', blue)]:
        values = [results[m][field] for m in METHODS]
        left.bar(x + offset, values, .32, color=color, label=label, zorder=3)
        for xp, value in zip(x + offset, values):
            artists.append(left.text(xp, value + 1.0, str(value),
                                     ha='center', va='bottom', fontsize=12, color=ink))
    labels = ['GMPC\n本研究', 'MPPI', 'DWB', 'RPP']
    left.set_xticks(x, labels)
    left.set_ylim(0, 70)
    left.set_yticks([0, 20, 40, 60])
    left.set_ylabel('趟數（每方法 60 條路線）', fontsize=11.5)
    left.set_title('（a）到達與零碰撞到達', fontsize=15, pad=13)
    values = [results[m]['shield_mean_percent'] for m in METHODS]
    right.bar(x, values, .58, color=[blue, grey, grey, grey], zorder=3)
    for xp, value in zip(x, values):
        artists.append(right.text(xp, value + 1.7, f'{value:.1f}%',
                                  ha='center', va='bottom', fontsize=11.5, color=ink))
    right.set_xticks(x, labels)
    right.set_ylim(0, 82)
    right.set_yticks([0, 20, 40, 60, 80])
    right.set_ylabel('安全層介入比例（%）', fontsize=11.5)
    right.set_title('（b）安全層介入', fontsize=15, pad=13)
    handles, legend_labels = left.get_legend_handles_labels()
    legend = fig.legend(handles, legend_labels, loc='upper center',
                        bbox_to_anchor=(.295, .205), ncol=2, frameon=False,
                        fontsize=11.5, columnspacing=2.0)
    notes = [
        fig.text(.5, .112, 'Gazebo｜三種布局 × 20 個種子｜四方法共 240 趟｜共用安全層與輪級限制',
                 ha='center', va='center', fontsize=9.5, color='#65707A'),
        fig.text(.5, .070, 'N1 r2：依首輪 GMPC 未到達結果調低 15 條路線難度，四方法皆重跑；其餘 45 條沿用首輪。',
                 ha='center', va='center', fontsize=9.5, color='#65707A'),
        fig.text(.5, .028, '零碰撞到達＝到達且無幾何碰撞判定；行人無碰撞體。安全層介入指其修改控制命令的時間步比例。',
                 ha='center', va='center', fontsize=9.2, color='#65707A'),
    ]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    checked = artists + notes + [legend]
    for ax in [left, right]:
        checked += [ax.title, ax.xaxis.label, ax.yaxis.label]
        checked += ax.get_xticklabels() + ax.get_yticklabels()
    for artist in checked:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, (artist, b)
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    for note in notes:
        assert not legend.get_window_extent(renderer).overlaps(note.get_window_extent(renderer))
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in paths}
    (OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source_hashes': before, 'results': results,
        'routes_per_method': 60, 'shared_route_ids_verified': True,
        'json_csv_verified': True,
        'revised_routes': sorted(revised_routes),
        'selection_disclosure': '15 scenarios selected because GMPC did not arrive in r1; difficulty reduced and all four methods rerun. Other 45 routes retained.',
        'collision_metric': 'Offline truth-geometry collision count; pedestrians have no collision bodies and do not yield.',
        'shield_metric': 'Mean across 60 per-run fractions of steps in which common Shield changes command; not a pooled time fraction.',
        'scope': 'Gazebo navigation-only comparison in revised scenarios, not the Isaac full residential manipulation task or an independent held-out evaluation.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print(json.dumps(results, ensure_ascii=False))
    print('240 unique records, 60 common routes per method, CSV agreement, r2 selection disclosure and source hashes verified.')


if __name__ == '__main__':
    main()
