#!/usr/bin/env python3
"""Export one standalone, horizontal residential mission flow diagram.

Uses the sequence recorded in the saved residential validation case. This
script does not modify the thesis, slide decks, or experiment records.
"""
import hashlib
import json
from pathlib import Path

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
SOURCE = ROOT / '預口試論文/overleaf/figsrc/ch04/residential_task_validation_data.json'
STEM = '住宅任務流程圖_橫向單排_20261129'


def main():
    before = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    source = json.loads(SOURCE.read_text())
    assert source['representative_run'] == 173
    assert len(source['mission']['stage_labels']) == 6
    plt = M.setup_rendering()
    from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

    labels = [
        '起點出發',
        '開門通行',
        '茶几取物\n並收納',
        '開抽屜\n取筆收納',
        '關閉抽屜',
        '回程穿門\n並關門',
        '返回起點',
    ]
    width, height = 13.3333333333, 1.90
    margin, gap = 0.18, 0.29
    box_width = (width - 2 * margin - 6 * gap) / 7
    y, box_height = 0.23, 1.43
    fig = plt.figure(figsize=(width, height), dpi=240)
    fig.patch.set_alpha(0)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, width), ylim=(height, 0))
    ax.axis('off')
    navy, blue = '#183B56', '#236D91'
    checks = []
    for i, label in enumerate(labels):
        x = margin + i * (box_width + gap)
        terminal = i in (0, len(labels) - 1)
        fill = navy if terminal else '#F1F6FA'
        color = 'white' if terminal else navy
        ax.add_patch(FancyBboxPatch(
            (x, y), box_width, box_height,
            boxstyle='round,pad=0,rounding_size=0.095',
            facecolor=fill, edgecolor=navy if terminal else blue,
            linewidth=1.25,
        ))
        ax.text(x + box_width / 2, y + 0.16, f'{i + 1:02d}',
                ha='center', va='top', fontsize=10.8,
                color='#C5DCEB' if terminal else blue, weight='bold')
        text = ax.text(x + box_width / 2, y + 0.87, label,
                       ha='center', va='center', fontsize=18.5,
                       linespacing=1.24, color=color, weight='bold')
        checks.append((text, x + 0.08, y + 0.49,
                       box_width - 0.16, box_height - 0.57))
        if i < len(labels) - 1:
            ax.add_patch(FancyArrowPatch(
                (x + box_width + 0.035, y + box_height / 2),
                (x + box_width + gap - 0.035, y + box_height / 2),
                arrowstyle='-|>', mutation_scale=14,
                linewidth=1.65, color=blue, shrinkA=0, shrinkB=0,
            ))
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for text, x, top, w, h in checks:
        bounds = text.get_window_extent(renderer)
        p0 = ax.transData.transform((x, top + h))
        p1 = ax.transData.transform((x + w, top))
        assert bounds.x0 >= p0[0] - 1, text.get_text()
        assert bounds.x1 <= p1[0] + 1, text.get_text()
        assert bounds.y0 >= p0[1] - 1, text.get_text()
        assert bounds.y1 <= p1[1] + 1, text.get_text()
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f'{STEM}.png', dpi=240, transparent=True)
    fig.savefig(OUT / f'{STEM}.svg', transparent=True)
    fig.savefig(OUT / f'{STEM}.pdf', transparent=True)
    plt.close(fig)
    assert before == hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    print(OUT / f'{STEM}.png')
    print('7 nodes in one horizontal row; 6 arrows; text bounds passed; source unchanged.')


if __name__ == '__main__':
    main()
