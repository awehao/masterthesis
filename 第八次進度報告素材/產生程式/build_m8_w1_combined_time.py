#!/usr/bin/env python3
"""Export a single slide-ready figure of W1 mission time and stage savings."""
import json

import numpy as np

import build_m8_w1_strategy_time as B
import build_m8_w1_stage_savings as P


STEM = 'W1_任務時間與分段節省_合併圖_20261129'


def main():
    before = B.digest(B.SOURCE)
    whole = json.loads((B.OUT / f'{B.STEM}_來源.json').read_text())
    stages = json.loads((B.OUT / f'{P.STEM}_來源.json').read_text())
    assert whole['source_sha256'] == stages['source_sha256'] == before
    assert stages['same_cohort_as'] == B.STEM
    assert whole['selected_records'] == stages['selected_records'] == 40
    assert whole['attempts'] == stages['attempts'] == 51

    plt = B.M.setup_rendering()
    fig = plt.figure(figsize=(13.6, 5.25))
    fig.patch.set_alpha(0)
    left = fig.add_axes([.055, .255, .345, .62])
    right = fig.add_axes([.595, .255, .365, .62])
    artists = []
    for ax in [left, right]:
        ax.patch.set_alpha(0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=11)

    x = np.array([0., 1.45])
    for j, (strategy, label, color) in enumerate([
            ('M', '移動中操作', '#236D91'), ('S', '嚴格停車操作', '#BA6B38')]):
        position = x + (j - .5) * .39
        means = [whole['results'][s]['means_s'][strategy] for s in ['N', 'C']]
        sd = [whole['results'][s]['sample_sd_s'][strategy] for s in ['N', 'C']]
        left.bar(position, means, width=.34, color=color, label=label,
                 yerr=sd, capsize=3, error_kw={'ecolor': '#37434E', 'elinewidth': .8}, zorder=3)
        for xp, mean, deviation in zip(position, means, sd):
            artists.append(left.text(xp, mean + deviation + 7, f'{mean:.1f}',
                                     ha='center', va='bottom', fontsize=12, color=color))
    for xp, space in zip(x, ['N', 'C']):
        artists.append(left.text(
            xp, 427, f"減少 {whole['results'][space]['time_reduction_percent']:.1f}%",
            ha='center', va='center', fontsize=12, color='#263545', weight='bold'))
    left.set_xticks(x, ['一般空間', '受限空間'])
    left.set_xlim(-.66, 2.11)
    left.set_ylim(0, 455)
    left.set_yticks(np.arange(0, 401, 100))
    left.set_ylabel('完整任務時間（s）', fontsize=11)
    left.set_title('（a）整體任務時間', fontsize=15, pad=13)
    left.grid(axis='y', color='#DCE1E6', linewidth=.65)
    legend_left = left.legend(loc='upper center', bbox_to_anchor=(.2275, .16),
                              bbox_transform=fig.transFigure,
                              ncol=2, frameon=False, fontsize=10.5,
                              handlelength=1.5, columnspacing=1.2)

    y = np.arange(len(P.PHASES))
    for j, (space, label, color) in enumerate([
            ('N', '一般空間', '#52616B'), ('C', '受限空間', '#B7C0C7')]):
        positions = y + (j - .5) * .34
        values = [v['paired_mean_saving_s'] for v in stages['results'][space]]
        right.barh(positions, values, height=.29, color=color, label=label, zorder=3)
        for yp, value in zip(positions, values):
            artists.append(right.text(value + .30, yp, f'{value:.1f}',
                                      ha='left', va='center', fontsize=11, color='#263545'))
    right.set_yticks(y, [p[0] for p in P.PHASES])
    right.tick_params(axis='y', length=0, pad=7)
    right.invert_yaxis()
    right.set_xlim(0, 27.5)
    right.set_xticks(np.arange(0, 26, 5))
    right.set_xlabel('平均節省時間（s，嚴格停車 − 移動中）', fontsize=10.5, labelpad=7)
    right.set_title('（b）各階段的時間差', fontsize=15, pad=13)
    right.grid(axis='x', color='#DCE1E6', linewidth=.65)
    legend_right = right.legend(loc='upper center', bbox_to_anchor=(.7775, .16),
                                bbox_transform=fig.transFigure,
                                ncol=2, frameon=False, fontsize=10.5,
                                handlelength=1.5, columnspacing=1.2)

    notes = [
        fig.text(.5, .065, '無行人；各空間 10 對種子，每條件取首次成功紀錄（51 次嘗試、40 筆納入）；左圖誤差棒為標準差。',
                 ha='center', va='center', fontsize=9, color='#65707A'),
        fig.text(.5, .028, '數值為模擬時間；右圖各階段包含其間導航與準備時間，未含最後返回起點。',
                 ha='center', va='center', fontsize=9, color='#65707A'),
    ]
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    checked = artists + notes + [legend_left, legend_right]
    for ax in [left, right]:
        checked += [ax.title, ax.xaxis.label, ax.yaxis.label]
        checked += ax.get_xticklabels() + ax.get_yticklabels()
    for artist in checked:
        b = artist.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, (artist, b)
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, (artist, b)
    for legend in [legend_left, legend_right]:
        for note in notes:
            assert not legend.get_window_extent(renderer).overlaps(note.get_window_extent(renderer))
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(B.OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.09)
    plt.close(fig)
    assert B.digest(B.SOURCE) == before
    (B.OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source': str(B.SOURCE.relative_to(B.ROOT)), 'source_sha256': before,
        'whole_mission_provenance': f'{B.STEM}_來源.json',
        'stage_provenance': f'{P.STEM}_來源.json',
        'attempts': 51, 'selected_records': 40,
        'selection': whole['selection'],
        'mission_results': whole['results'], 'stage_results': stages['results'],
        'scope': whole['scope'], 'stage_scope': stages['scope'],
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(B.OUT / f'{STEM}.png')
    print('Two panels, identical cohort and source hash; artist bounds verified.')


if __name__ == '__main__':
    main()
