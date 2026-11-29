#!/usr/bin/env python3
"""Export one W1 strategy-comparison chart from saved first-success records."""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import numpy as np

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'evaluation/results/w1/w1_summary.json'
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = 'W1_移動中與嚴格停車_任務時間比較_20261129'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    before = digest(SOURCE)
    data = json.loads(SOURCE.read_text())
    rows = data['runs']
    selected = {}
    for row in sorted(rows, key=lambda r: r['run']):
        key = (row['strategy'], row['space'], row['seed'])
        if row['verdict'] == 'OK' and key not in selected:
            selected[key] = row
    assert len(rows) == 51 and len(selected) == 40
    stats = {}
    for space in ['N', 'C']:
        values = {}
        ids = {}
        for strategy in ['M', 'S']:
            group = [selected[(strategy, space, seed)] for seed in range(1, 11)]
            values[strategy] = np.array([r['mission_s'] for r in group], float)
            ids[strategy] = [r['run'] for r in group]
            ref = data['summary'][f'{space}|{strategy}']
            assert abs(float(values[strategy].mean()) - ref['mission_mean']) <= .051
            assert abs(float(values[strategy].std(ddof=1)) - ref['mission_sd']) <= .051
        difference = values['M'] - values['S']
        assert np.all(difference < 0)
        stats[space] = {
            'means_s': {s: float(v.mean()) for s, v in values.items()},
            'sample_sd_s': {s: float(v.std(ddof=1)) for s, v in values.items()},
            'paired_difference_mean_s': float(difference.mean()),
            'time_reduction_percent': float(-difference.mean() / values['S'].mean() * 100),
            'selected_run_ids': ids,
        }

    plt = M.setup_rendering()
    fig, ax = plt.subplots(figsize=(9.4, 5.4))
    fig.patch.set_alpha(0)
    ax.patch.set_alpha(0)
    colors = {'M': '#236D91', 'S': '#BA6B38'}
    labels = {'M': '移動中操作', 'S': '嚴格停車操作'}
    x = np.array([0., 1.30])
    artists = []
    for j, strategy in enumerate(['M', 'S']):
        position = x + (j - .5) * .36
        means = [stats[space]['means_s'][strategy] for space in ['N', 'C']]
        sd = [stats[space]['sample_sd_s'][strategy] for space in ['N', 'C']]
        ax.bar(position, means, width=.31, color=colors[strategy], label=labels[strategy],
               yerr=sd, capsize=3, error_kw={'ecolor': '#37434E', 'elinewidth': .9},
               zorder=3)
        for xp, mean, deviation in zip(position, means, sd):
            artists.append(ax.text(
                xp, mean + deviation + 7, f'{mean:.1f} ± {deviation:.1f}',
                ha='center', va='bottom', fontsize=11.5, color=colors[strategy]))
    for xp, space in zip(x, ['N', 'C']):
        artists.append(ax.text(
            xp, 418, f"平均時間減少 {stats[space]['time_reduction_percent']:.1f}%",
            ha='center', va='center', fontsize=12.7, color='#263545', weight='bold'))
    ax.set_xticks(x, ['一般空間', '受限空間'], fontsize=13)
    ax.set_xlim(-.62, 1.92)
    ax.set_ylim(0, 445)
    ax.set_yticks(np.arange(0, 401, 100))
    ax.set_ylabel('完整任務時間（s，模擬時間）', fontsize=12)
    ax.set_title('無行人條件：完整住宅任務時間比較', fontsize=16, pad=13)
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.10), ncol=2,
              frameon=False, fontsize=12)
    ax.spines[['top', 'right']].set_visible(False)
    ax.tick_params(axis='y', labelsize=11)
    ax.grid(axis='y', color='#DCE1E6', linewidth=.65, zorder=0)
    ax.set_axisbelow(True)
    note = fig.text(
        .5, .025,
        '各空間 10 對種子；每條件取首次成功紀錄（51 次嘗試、40 筆納入）；標示平均 ± 標準差',
        ha='center', va='center', fontsize=9.5, color='#65707A')
    fig.tight_layout(rect=[0, .055, 1, 1])
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in artists + [note, ax.title, ax.yaxis.label, ax.get_legend()]:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == digest(SOURCE)
    (OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source': str(SOURCE.relative_to(ROOT)), 'source_sha256': before,
        'experiment': 'W1 first-success strategy comparison, no walkers.',
        'selection': 'First successful run by numeric run id per strategy/space/seed.',
        'attempts': len(rows), 'selected_records': len(selected),
        'seeds_per_space': list(range(1, 11)), 'results': stats,
        'error_bars': 'Sample standard deviation, ddof=1.',
        'time_reduction_denominator': 'Strict-parking mean mission time in the same space.',
        'contact_operation': 'Opening, pulling/pushing drawer and return-door contact stages retain whole-body coordination for both strategies.',
        'scope': 'Two strategies of the same controller; conditional completion times, not an external-controller or reliability comparison.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print(json.dumps(stats, ensure_ascii=False))


if __name__ == '__main__':
    main()
