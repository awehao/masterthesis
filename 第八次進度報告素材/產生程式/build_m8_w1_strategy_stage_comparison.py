#!/usr/bin/env python3
"""Compare moving and strict-parking times with consistent strategy colors."""
import json

import numpy as np

import build_m8_w1_strategy_time as B
import build_m8_w1_stage_savings as P


STEM = 'W1_移動中與停車_任務與階段耗時比較_20261129'
STAGE_STEM = 'W1_移動中與停車_各階段耗時比較_20261129'
STRATEGIES = [
    ('M', '移動中操作', '#236D91'),
    ('S', '嚴格停車操作', '#BA6B38'),
]


def verify_data(whole, stages):
    data = json.loads(B.SOURCE.read_text())
    selected = {}
    for row in sorted(data['runs'], key=lambda r: r['run']):
        key = row['strategy'], row['space'], row['seed']
        if row['verdict'] == 'OK' and key not in selected:
            selected[key] = row
    assert len(selected) == 40 and len(data['runs']) == 51
    for space in ['N', 'C']:
        for strategy, _, _ in STRATEGIES:
            rows = [selected[(strategy, space, seed)] for seed in range(1, 11)]
            assert [r['run'] for r in rows] == whole['results'][space]['selected_run_ids'][strategy]
            assert np.isclose(np.mean([r['mission_s'] for r in rows]),
                              whole['results'][space]['means_s'][strategy])
            for i, (label, _, _) in enumerate(P.PHASES):
                values = [r['ops'][label]['t'] for r in rows]
                assert all(r['ops'][label]['state'] == '完成' for r in rows)
                field = 'moving_mean_s' if strategy == 'M' else 'strict_mean_s'
                assert np.isclose(np.mean(values), stages['results'][space][i][field])


def style_axes(ax):
    ax.patch.set_alpha(0)
    ax.spines[['top', 'right']].set_visible(False)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=11)


def plot_whole(ax, whole, artists):
    x = np.array([0., 1.45])
    for j, (strategy, label, color) in enumerate(STRATEGIES):
        position = x + (j - .5) * .39
        means = [whole['results'][s]['means_s'][strategy] for s in ['N', 'C']]
        sd = [whole['results'][s]['sample_sd_s'][strategy] for s in ['N', 'C']]
        ax.bar(position, means, width=.34, color=color, label=label,
               yerr=sd, capsize=3, error_kw={'ecolor': '#37434E', 'elinewidth': .8}, zorder=3)
        for xp, mean, deviation in zip(position, means, sd):
            artists.append(ax.text(xp, mean + deviation + 7, f'{mean:.1f}',
                                   ha='center', va='bottom', fontsize=11.5, color=color))
    for xp, space in zip(x, ['N', 'C']):
        artists.append(ax.text(
            xp, 427, f"減少 {whole['results'][space]['time_reduction_percent']:.1f}%",
            ha='center', va='center', fontsize=11.5, color='#263545', weight='bold'))
    ax.set_xticks(x, ['一般空間', '受限空間'])
    ax.set_xlim(-.70, 2.15)
    ax.set_ylim(0, 455)
    ax.set_yticks(np.arange(0, 401, 100))
    ax.set_ylabel('完整任務時間（s）', fontsize=11)
    ax.set_title('（a）整體任務時間', fontsize=14, pad=13)
    ax.grid(axis='y', color='#DCE1E6', linewidth=.65)


def plot_stages(ax, stages, space, title, show_labels, artists):
    y = np.arange(len(P.PHASES))
    for j, (strategy, label, color) in enumerate(STRATEGIES):
        positions = y + (j - .5) * .34
        field = 'moving_mean_s' if strategy == 'M' else 'strict_mean_s'
        values = [v[field] for v in stages['results'][space]]
        ax.barh(positions, values, height=.29, color=color, label=label, zorder=3)
        for yp, value in zip(positions, values):
            artists.append(ax.text(value + 1.2, yp, f'{value:.1f}',
                                   ha='left', va='center', fontsize=10.5, color=color))
    labels = [p[0] for p in P.PHASES] if show_labels else [''] * len(P.PHASES)
    ax.set_yticks(y, labels)
    ax.tick_params(axis='y', length=0, pad=8)
    ax.invert_yaxis()
    ax.set_xlim(0, 137.5)
    ax.set_xticks([0, 40, 80, 120])
    ax.set_xlabel('平均階段耗時（s）', fontsize=11, labelpad=8)
    ax.set_title(title, fontsize=13, pad=13)
    ax.grid(axis='x', color='#DCE1E6', linewidth=.65)


def export_figure(plt, whole, stages, include_whole):
    stem = STEM if include_whole else STAGE_STEM
    fig = plt.figure(figsize=(14.8 if include_whole else 11.8, 5.3))
    fig.patch.set_alpha(0)
    axes, artists = [], []
    if include_whole:
        ax = fig.add_axes([.060, .255, .275, .61])
        axes.append(ax)
        style_axes(ax)
        plot_whole(ax, whole, artists)
        positions = [[.50, .255, .21, .61], [.77, .255, .21, .61]]
        titles = ['（b）階段耗時：一般空間', '（c）階段耗時：受限空間']
    else:
        positions = [[.17, .255, .335, .61], [.61, .255, .335, .61]]
        titles = ['一般空間', '受限空間']
    for i, (space, position, title) in enumerate(zip(['N', 'C'], positions, titles)):
        ax = fig.add_axes(position)
        axes.append(ax)
        style_axes(ax)
        plot_stages(ax, stages, space, title, i == 0, artists)
    handles, labels = axes[-1].get_legend_handles_labels()
    legend = fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(.5, .16),
                        ncol=2, frameon=False, fontsize=12,
                        handlelength=1.7, columnspacing=2.5)
    notes = [
        fig.text(.5, .065, '無行人；各空間 10 對種子，每條件取首次成功紀錄（51 次嘗試、40 筆納入）。'
                 + ('整體時間誤差棒為標準差。' if include_whole else ''),
                 ha='center', va='center', fontsize=9, color='#65707A'),
        fig.text(.5, .028, '數值為模擬時間；各階段包含其間導航與準備時間，五個階段未含最後返回起點。',
                 ha='center', va='center', fontsize=9, color='#65707A'),
    ]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    checked = artists + notes + [legend]
    for ax in axes:
        checked += [ax.title, ax.xaxis.label, ax.yaxis.label]
        checked += ax.get_xticklabels() + ax.get_yticklabels()
    for artist in checked:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, (artist, b)
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    for note in notes:
        assert not legend.get_window_extent(renderer).overlaps(note.get_window_extent(renderer))
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(B.OUT / f'{stem}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    print(B.OUT / f'{stem}.png')
    return stem


def main():
    before = B.digest(B.SOURCE)
    whole = json.loads((B.OUT / f'{B.STEM}_來源.json').read_text())
    stages = json.loads((B.OUT / f'{P.STEM}_來源.json').read_text())
    assert whole['source_sha256'] == stages['source_sha256'] == before
    assert stages['same_cohort_as'] == B.STEM
    verify_data(whole, stages)
    plt = B.M.setup_rendering()
    for include_whole in [True, False]:
        stem = export_figure(plt, whole, stages, include_whole)
        (B.OUT / f'{stem}_來源.json').write_text(json.dumps({
            'source': str(B.SOURCE.relative_to(B.ROOT)), 'source_sha256': before,
            'whole_mission_provenance': f'{B.STEM}_來源.json',
            'stage_provenance': f'{P.STEM}_來源.json',
            'attempts': 51, 'selected_records': 40,
            'selection': whole['selection'],
            'color_encoding': {'blue': 'M: moving operation', 'orange': 'S: strict parking'},
            'space_encoding': 'Separate stage panels, with the same axes and strategy colors.',
            'stage_statistic': 'Mean stage duration per strategy and space; not a savings bar.',
            'mission_results': whole['results'], 'stage_results': stages['results'],
            'scope': whole['scope'], 'stage_scope': stages['scope'],
            'source_unchanged': True,
        }, ensure_ascii=False, indent=2))
    assert B.digest(B.SOURCE) == before
    print('Both charts use consistent strategy colors; all means rechecked against the 40 source records.')


if __name__ == '__main__':
    main()
