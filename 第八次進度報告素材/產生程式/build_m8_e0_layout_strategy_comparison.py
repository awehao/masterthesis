#!/usr/bin/env python3
"""Slide-ready E0 complete-mission M/S comparison across layout and traffic."""
import csv
import hashlib
import json
import os
import sys
from decimal import Decimal
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = 'E0_不同格局與行人條件_MS整機比較_20261130'
sys.path.insert(0, str(ROOT / 'evaluation'))
import e0_summary as E


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stable_mean(values):
    # Stored mission durations have one decimal place; retain their exact mean.
    return float(sum(Decimal(str(v)) for v in values) / Decimal(len(values)))


def main():
    e0_csv = ROOT / 'evaluation/results/e0/runs.csv'
    w1_csv = ROOT / 'evaluation/results/w1/runs.csv'
    probes = ROOT / 'evaluation/results/e0/runs_b_v1_probe.csv'
    w1_inputs = list(csv.reader(w1_csv.open()))
    e0_inputs = list(csv.reader(e0_csv.open()))
    relevant = [r for r in w1_inputs if r[2] == 'N'] + e0_inputs
    run_ids = [int(r[0]) for r in relevant]
    assert len(run_ids) == len(set(run_ids)) == 103
    sources = [e0_csv, w1_csv, probes,
               ROOT / 'evaluation/e0_summary.py', ROOT / 'evaluation/w1_summary.py',
               ROOT / '第八次進度報告素材/產生程式/seed_batch_analyze.py',
               ROOT / 'evaluation/experiments/20261121_m8_house_r2w3_scene.json',
               ROOT / 'evaluation/experiments/20261129_m8_house_e0b_scene.json',
               ROOT / 'evaluation/results/plan1127/N1_決策紀錄.md']
    absent = []
    for run in run_ids:
        folder = ROOT / f'evaluation/runs/m8house_d2_unified_{run}'
        paths = [folder / name for name in ['world.log', 'sup.log', 'log.npz', 'd2_d2w.json', 'result.json']]
        paths += [ROOT / f'evaluation/experiments/20261119_m8_house_d2_unified{run}_registration.json']
        for path in paths:
            if path.exists():
                sources.append(path)
            else:
                absent.append(str(path.relative_to(ROOT)))
    before = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    rows = E.load()
    selected, attempts = E.pick_ok(rows)
    reference_summary = E.summarize(rows)
    assert len(rows) == 103 and len(selected) == len(attempts) == 80
    assert reference_summary['attempts']['ok_cells'] == 80
    stats = {}
    for layout in ['A', 'B']:
        for traffic in ['N', 'W']:
            key = f'{layout}|{traffic}'
            group = {}
            for strategy in ['M', 'S']:
                picked = [selected[(strategy, layout, traffic, seed)] for seed in range(1, 11)]
                for r in picked:
                    assert r['verdict'] == 'OK'
                    assert all(op['state'] == '完成' for op in r['ops'].values())
                    result = json.loads((ROOT / f"evaluation/runs/m8house_d2_unified_{r['run']}/result.json").read_text())
                    assert len(result['bin']['end']) == 2
                    assert all(b['in_bin'] for b in result['bin']['end'])
                    assert bool(result['walkers']) == (traffic == 'W')
                    expected_start = [1.5, -4.5] if layout == 'A' else [2.9, -4.1]
                    assert np.allclose(result['readback']['start_base'][:2], expected_start, atol=.01)
                values = [r['mission_s'] for r in picked]
                mean = stable_mean(values)
                ref = reference_summary[f'{layout}|{traffic}|{strategy}']
                assert ref['n_ok'] == len(values) == 10
                assert abs(mean - ref['mission_mean']) <= .051
                group[strategy] = {
                    'mean_s': mean, 'sample_sd_s': float(np.std(values, ddof=1)),
                    'mission_times_s': values, 'run_ids': [r['run'] for r in picked],
                    'attempts': ref['attempts'], 'selected_n': 10,
                }
            moving = np.array(group['M']['mission_times_s'])
            strict = np.array(group['S']['mission_times_s'])
            paired = strict - moving
            group['mean_saving_s'] = group['S']['mean_s'] - group['M']['mean_s']
            group['time_reduction_percent'] = 100 * group['mean_saving_s'] / group['S']['mean_s']
            group['moving_faster_pairs'] = int(np.sum(paired > 0))
            group['paired_difference_M_minus_S'] = reference_summary[f'paired|{layout}|{traffic}|M_minus_S']
            assert np.isclose(group['mean_saving_s'], paired.mean())
            stats[key] = group

    plt = M.setup_rendering()
    fig = plt.figure(figsize=(11.5, 6.4))
    fig.patch.set_alpha(0)
    ax = fig.add_axes([.085, .265, .89, .56])
    ax.patch.set_alpha(0)
    x = np.array([0., 1.2, 2.7, 3.9])
    conditions = ['A|N', 'A|W', 'B|N', 'B|W']
    text_artists = []
    ax.axvline(1.95, color='#AAB4BC', linewidth=.8, linestyle=(0, (4, 4)), zorder=1)
    for j, (strategy, label, color) in enumerate([
            ('M', '移動中操作（M）', '#236D91'),
            ('S', '嚴格停車操作（S）', '#BA6B38')]):
        position = x + (j - .5) * .38
        means = [stats[k][strategy]['mean_s'] for k in conditions]
        sd = [stats[k][strategy]['sample_sd_s'] for k in conditions]
        ax.bar(position, means, width=.34, color=color, label=label,
               yerr=sd, capsize=3, zorder=3,
               error_kw={'ecolor': '#37434E', 'elinewidth': 1})
        for xp, mean, deviation in zip(position, means, sd):
            text_artists.append(ax.text(xp, mean + deviation + 6,
                                        f'{mean:.1f}', ha='center', va='bottom',
                                        fontsize=12, color=color))
    for xp, key in zip(x, conditions):
        text_artists.append(ax.text(
            xp, 480, f"平均減少 {stats[key]['time_reduction_percent']:.1f}%",
            ha='center', va='center', fontsize=11.5, color='#263545', weight='bold'))
    ax.set_xticks(x, ['格局 A\n無行人', '格局 A\n有行人', '格局 B\n無行人', '格局 B\n有行人'], fontsize=12)
    ax.set_xlim(-.7, 4.6)
    ax.set_ylim(0, 510)
    ax.set_yticks([0, 100, 200, 300, 400, 500])
    ax.tick_params(axis='y', labelsize=11)
    ax.set_ylabel('完整住宅任務時間（s，模擬時間）', fontsize=12)
    ax.spines[['top', 'right']].set_visible(False)
    ax.set_axisbelow(True)
    ax.grid(axis='y', color='#DCE1E6', linewidth=.65)
    heading = fig.suptitle('不同格局與行人條件下的整機任務耗時', fontsize=17, y=.975)
    handles, labels = ax.get_legend_handles_labels()
    legend = fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.5, .925),
                        frameon=False, ncol=2, fontsize=12, columnspacing=2.5)
    footnotes = [
        '各條件 10 對種子；每格取首次成功，共 80 筆成功紀錄；A 無行人沿用 W1；誤差棒為標準差。',
        '納入 103 次嘗試，另有 B 初版 3 次試跑；格局 B 曾依試跑調整一次通道開口配置。',
        '抓持採理想連接（FixedJoint）；本圖比較成功趟的耗時，不代表整批成功率。',
    ]
    notes = [fig.text(.5, ypos, content, ha='center', va='center', fontsize=9.5, color='#65707A')
             for ypos, content in zip([.13, .085, .04], footnotes)]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    checked = text_artists + notes + [heading, legend, ax.yaxis.label]
    checked += ax.get_xticklabels() + ax.get_yticklabels()
    for artist in checked:
        bounds = artist.get_window_extent(renderer)
        assert bounds.x0 >= -1 and bounds.y0 >= -1, (artist, bounds)
        assert bounds.x1 <= fig.bbox.x1 + 1 and bounds.y1 <= fig.bbox.y1 + 1, (artist, bounds)
    assert not heading.get_window_extent(renderer).overlaps(legend.get_window_extent(renderer))
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in sources}
    (OUT / f'{STEM}_資料與來源.json').write_text(json.dumps({
        'source_hashes': before, 'absent_attempt_files': absent,
        'runs': rows, 'summary': reference_summary, 'plotted_statistics': stats,
        'selected_records': 80, 'attempts_included': 103,
        'excluded_B_v1_probe_attempts': list(csv.reader(probes.open())),
        'selection': 'First complete successful run per strategy/layout/traffic/seed; 10 paired seeds per condition.',
        'completion_check': 'All 80 selected runs complete the five operation intervals; both objects remain in the bin at end; final return passes the analyzer criterion.',
        'time_origin': 'd2_takeover to world_end, in simulation seconds.',
        'time_reduction_denominator': 'Mean strict-parking mission time for the same layout and traffic condition.',
        'error_bars': 'Sample standard deviation (ddof=1), 10 selected runs per bar.',
        'layout_B_disclosure': 'B v1 probe failures led to one geometry revision of the connecting opening (v2 x in [-2,0]); probe runs 348-350 preserved outside main batch. Not an untouched held-out scene.',
        'scope': 'Two execution strategies of this control system, complete Isaac residential task, known map/task sequence/coarse priors, ideal FixedJoint grasps. Conditional completion-time comparison, not first-attempt success rate, external-controller superiority or real-time proof.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    for key, group in stats.items():
        print(key, f"M={group['M']['mean_s']:.1f}, S={group['S']['mean_s']:.1f}, saving={group['mean_saving_s']:.1f}s ({group['time_reduction_percent']:.1f}%)")
    print('80 selected completions from 103 attempts; all objects and stages checked; source hashes unchanged.')


if __name__ == '__main__':
    main()
