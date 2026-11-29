#!/usr/bin/env python3
"""Export a standalone method diagram for mechanism operation and compensation.

This is a control architecture schematic, not an experimental result. The
mechanism references, opening-only pose constraints, delay prediction, and
stage-dependent compensation follow the saved thesis and mission code.
"""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')

import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = '機構操作與執行補償_方法流程圖_20261129'
SOURCES = [
    ROOT / '預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex',
    ROOT / 'evaluation/door_open_exec_ctrl.py',
    ROOT / 'evaluation/door_drawer_ctrl.py',
    ROOT / 'evaluation/door_motm_grasp_ctrl.py',
    ROOT / 'evaluation/door_pick_ctrl.py',
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    before = {str(p.relative_to(ROOT)): digest(p) for p in SOURCES}
    plt = M.setup_rendering()
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

    width, height = 14.0, 5.50
    fig = plt.figure(figsize=(width, height), dpi=240)
    fig.patch.set_alpha(0)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, width), ylim=(6.15, .65))
    ax.axis('off')
    ink, blue, grey = '#252B33', '#214D70', '#737D88'
    checks = []
    arrow_count = 0

    def label(x, y, value, size=14, color=ink, bold=False, region=None):
        t = ax.text(x, y, value, ha='center', va='center', fontsize=size,
                    color=color, weight='bold' if bold else 'normal',
                    linespacing=1.45, zorder=4)
        checks.append((t, region))
        return t

    def box(x, y, w, h, fill='#F5F7F9', edge=grey):
        ax.add_patch(FancyBboxPatch(
            (x, y), w, h, boxstyle='round,pad=0,rounding_size=0.08',
            facecolor=fill, edgecolor=edge, linewidth=1.05, zorder=1))
        return (x + .12, y + .08, w - .24, h - .16)

    def arrow(start, end, color=blue, lw=1.3, head=True):
        nonlocal arrow_count
        if head:
            ax.add_patch(FancyArrowPatch(
                start, end, arrowstyle='-|>', mutation_scale=12,
                linewidth=lw, color=color, shrinkA=0, shrinkB=0,
                zorder=3))
            arrow_count += 1
        else:
            ax.plot([start[0], end[0]], [start[1], end[1]],
                    color=color, lw=lw, zorder=3)

    # Three method stages, without measured quantities or trajectory claims.
    left = box(.25, .90, 3.45, 2.85)
    middle = box(5.20, .90, 3.60, 2.85, fill='#F0F5F9', edge=blue)
    right = box(10.30, .90, 3.45, 2.85)
    label(1.975, 1.35, '機構操作參考', 18, blue, True, left)
    label(1.975, 2.05, '門：圓弧參考', 14.5, region=left)
    label(1.975, 2.60, '抽屜：直線參考', 14.5, region=left)
    label(1.975, 3.22, '依把手位姿與已知機構幾何建立', 11.5,
          color=grey, region=left)

    label(7.00, 1.35, '全身 GMPC', 19, blue, True, middle)
    label(7.00, 2.04, '協調底盤與手臂', 14.5, region=middle)
    ax.plot([5.48, 8.52], [2.43, 2.43], color='#CBD3DB', lw=.75)
    label(7.00, 2.82, '關節與輪級限制', 14, region=middle)
    label(7.00, 3.33, '開門：閉鏈位姿約束', 14, blue, region=middle)

    label(12.025, 1.35, '命令核對與執行', 18, blue, True, right)
    label(12.025, 2.04, '依排程執行命令', 14, region=right)
    label(12.025, 2.62, '底盤與手臂命令', 14,
          region=right)
    label(12.025, 3.22, '機器人運動與量測', 14, region=right)

    arrow((3.76, 2.15), (5.14, 2.15))
    label(4.45, 1.67, '末端參考', 12.5, blue)
    label(4.45, 2.72, '依任務條件\n微調末端目標', 11.4, grey)
    arrow((8.86, 2.15), (10.24, 2.15))
    label(9.55, 1.67, '控制命令', 12.5, blue)

    # Execution feedback corrects the initial state/model supplied to GMPC.
    # Bias estimation and target integration are explicitly conditional.
    bottom = box(5.20, 4.60, 8.55, 1.35)
    label(9.475, 4.91, '狀態預測與偏差修正', 15, blue, True, bottom)
    label(9.475, 5.34, '延遲補償：預測命令生效時的狀態', 13,
          region=bottom)
    label(9.475, 5.70, '追蹤補償：接近目標時，依任務條件修正模型偏差', 12.4,
          region=bottom)

    arrow((12.025, 3.81), (12.025, 4.54))
    label(10.50, 4.17, '量測狀態、設定點與實際輸入', 11.7, grey)
    arrow((5.14, 5.27), (4.47, 5.27), head=False)
    arrow((4.47, 5.27), (4.47, 3.33), head=False)
    arrow((4.47, 3.33), (5.14, 3.33))
    label(3.37, 4.37, '生效時刻狀態\n與修正後模型', 12.2, blue)

    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for t, region in checks:
        b = t.get_window_extent(renderer)
        assert b.x0 >= -1 and b.y0 >= -1, t.get_text()
        assert b.x1 <= fig.bbox.x1 + 1 and b.y1 <= fig.bbox.y1 + 1, t.get_text()
        if region is not None:
            x, y, w, h = region
            p0 = ax.transData.transform((x, y + h))
            p1 = ax.transData.transform((x + w, y))
            assert b.x0 >= p0[0] - 1 and b.x1 <= p1[0] + 1, t.get_text()
            assert b.y0 >= p0[1] - 1 and b.y1 <= p1[1] + 1, t.get_text()
    # The diagram has one forward path and one execution-feedback loop.
    assert arrow_count == 4
    assert not any(word in t.get_text() for t, _ in checks
                   for word in ['世界', '凍結'])
    OUT.mkdir(parents=True, exist_ok=True)
    for suffix in ['png', 'svg', 'pdf']:
        fig.savefig(OUT / f'{STEM}.{suffix}', dpi=300, transparent=True,
                    bbox_inches='tight', pad_inches=.07)
    plt.close(fig)
    assert before == {str(p.relative_to(ROOT)): digest(p) for p in SOURCES}
    (OUT / f'{STEM}_來源.json').write_text(json.dumps({
        'source_hashes': before,
        'kind': 'Standalone method/architecture diagram, not experimental evidence.',
        'mechanism_references': 'Door hinge rotation; drawer rail translation.',
        'door_constraint_scope': 'Opening QP; selected prediction steps; pose-error tolerance.',
        'drawer_constraint_scope': 'Rail-compatible references; no claim of the same opening contact tube.',
        'delay': 'Forward prediction using current state, setpoint and queued commands; effective-time reference alignment.',
        'bias': 'Door-handle approach update; frozen at closure and inherited by subsequent stages.',
        'display_compensation': '以目標統一描述追蹤補償；偏差估測與末端目標微調仍依各階段條件啟用。',
        'target_adjustment': 'Bounded TCP position correction, conditionally enabled near approach completion.',
        'outputs': 'Transparent PNG, editable-text SVG, and vector PDF.',
        'source_unchanged': True,
    }, ensure_ascii=False, indent=2))
    print(OUT / f'{STEM}.png')
    print('Text bounds, four directed arrows, and source integrity checks passed.')


if __name__ == '__main__':
    main()
