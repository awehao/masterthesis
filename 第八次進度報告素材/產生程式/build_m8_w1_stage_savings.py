#!/usr/bin/env python3
"""W1 stage savings, using exactly the cohort in the preceding time chart."""
import json
from pathlib import Path

import numpy as np

import build_m8_w1_strategy_time as B


STEM = 'W1_各操作階段_平均節省時間_20261129'
PHASES = [
    ('開門', 'takeover', 'pass_start'),
    ('圓柱取放收納', 'pass_start', 'cyl_binned'),
    ('開抽屜＋取筆收納', 'cyl_binned', 'pen_binned'),
    ('關抽屜', 'pen_binned', 'dr_closed'),
    ('回程開關門', 'dr_closed', 'door_closed'),
]


def main():
    before = B.digest(B.SOURCE)
    data = json.loads(B.SOURCE.read_text())
    preceding = json.loads((B.OUT / f'{B.STEM}_來源.json').read_text())
    assert preceding['source_sha256'] == before
    selected = {}
    for row in sorted(data['runs'], key=lambda r: r['run']):
        key = (row['strategy'], row['space'], row['seed'])
        if row['verdict'] == 'OK' and key not in selected:
            selected[key] = row
    assert len(selected) == 40
    stats = {}
    for space in ['N', 'C']:
        for strategy in ['M', 'S']:
            ids = [selected[(strategy, space, seed)]['run'] for seed in range(1, 11)]
            assert ids == preceding['results'][space]['selected_run_ids'][strategy]
        stats[space] = []
        for label, begin, end in PHASES:
            values = {}
            for strategy in ['M', 'S']:
                phases = [selected[(strategy, space, seed)]['ops'][label]
                          for seed in range(1, 11)]
                assert all(p['state'] == '完成' for p in phases)
                values[strategy] = np.array([p['t'] for p in phases], float)
                assert np.isfinite(values[strategy]).all()
            saving = values['S'] - values['M']
            assert np.all(saving > 0)
            stats[space].append({
                'label': label, 'event_interval': [begin, end], 'pairs': 10,
                'moving_mean_s': float(values['M'].mean()),
                'strict_mean_s': float(values['S'].mean()),
                'paired_mean_saving_s': float(saving.mean()),
                'paired_saving_sample_sd_s': float(saving.std(ddof=1)),
            })

    plt = B.M.setup_rendering()
    fig, ax = plt.subplots(figsize=(10.0, 5.7))
    fig.patch.set_alpha(0)
    ax.patch.set_alpha(0)
    y = np.arange(len(PHASES))
    text_artists = []
    for j, (space, label, color) in enumerate([
            ('N', '一般空間', '#236D91'), ('C', '受限空間', '#8C9BA8')]):
        positions = y + (j - .5) * .34
        values = [v['paired_mean_saving_s'] for v in stats[space]]
        ax.barh(positions, values, height=.29, color=color, label=label, zorder=3)
        for yp, value in zip(positions, values):
            text_artists.append(ax.text(
                value + .25, yp, f'{value:.1f}', ha='left', va='center',
                color='#263545', fontsize=12))
    ax.set_yticks(y, [v[0] for v in PHASES], fontsize=12)
    ax.invert_yaxis()
    ax.set_xlim(0, 27.0)
    ax.set_xticks(np.arange(0, 26, 5))
    ax.set_xlabel('平均節省時間（s，嚴格停車 − 移動中）', fontsize=12, labelpad=9)
    ax.set_title('移動中操作的各階段時間節省', fontsize=16, pad=13)
    ax.legend(frameon=False, loc='lower right', fontsize=11.5)
    ax.spines[['top', 'right']].set_visible(False)
    ax.tick_params(axis='x', labelsize=11)
    ax.tick_params(axis='y', length=0, pad=9)
    ax.grid(axis='x', linewidth=.65, color='#DCE1E6', zorder=0)
    ax.set_axisbelow(True)
    note = fig.text(
        .5, .025,
        '無行人；沿用前頁首次成功紀錄，各空間 10 對種子；各階段依事件切分，包含其間導航時間',
        ha='center', va='center', fontsize=9.5, color='#65707A')
    fig.tight_layout(rect=[0, .065, 1, 1])
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for artist in text_artists + [note, ax.title, ax.xaxis.label, ax.get_legend()]:
        bounds = artist.get_window_extent(renderer)
        assert bounds.x0 >= -1 and bounds.y0 >= -1
        assert bounds.x1 <= fig.bbox.x1 + 1 and bounds.y1 <= fig.bbox.y1 + 1
    B.OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(B.OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert before == B.digest(B.SOURCE)
    (B.OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source': str(B.SOURCE.relative_to(B.ROOT)), 'source_sha256': before,
        'same_cohort_as': B.STEM, 'selected_records': 40, 'attempts': len(data['runs']),
        'selection': 'First complete successful run per strategy/space/seed; identical run ids to preceding plot.',
        'statistic': 'Mean of 10 seed-paired strict-parking minus moving-operation stage times.',
        'results': stats,
        'scope': 'No walkers; intervals include navigation/preparation between events. Five operation stages; final return to start is outside this plot.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(B.OUT / f'{STEM}.png')
    print('Same 40 selected records; all five stages verified; source hash unchanged.')


if __name__ == '__main__':
    main()
