"""Task-process snapshots for Section 4 (operation strategy comparison, constrained space).

Frames come from the existing Isaac state-replay video of one completed moving-manipulation
record in the constrained space (no new simulation). Frames are selected from the recorded
event times, the replay overlay bars (internal run name, seed) are cropped away, and the six
stages are tiled with DFKai-SB sub-captions. Provenance is written next to the figure.
"""
from pathlib import Path
import hashlib
import json
import subprocess
import tempfile

import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'evaluation/experiments').is_dir())
VID_DIR = ROOT / '第八次進度報告素材/影片/20261130_住宅格局與受限空間'
VIDEO = VID_DIR / 'W1_受限空間_3D整機跟拍_4倍速.mp4'
META = VID_DIR / 'W1_受限空間_3D整機跟拍_4倍速.json'
RUN_DIR = ROOT / 'evaluation/runs/m8house_d2_unified_241'
OUT = HERE / 'figsrc/ch04'
STEM = 'task_process_snapshots'
CROP_Y = (72, 674)            # 去除重播影片上方標題列（0–67）與下方來源列（678–719）
CROP_X = (120, 1160)

KAIU = HERE.parent / 'overleaf/fonts/kaiu.ttf'
font_manager.fontManager.addfont(str(KAIU))
FONT = font_manager.FontProperties(fname=str(KAIU))


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    meta = json.loads(META.read_text())
    frames = meta['frames']
    events = json.loads((RUN_DIR / 'd2_d2w.json').read_text())['events']

    def ev(what, after=0.0, **match):
        for e in events:
            if e['what'] == what and e['t'] >= after and all(e.get(k) == v for k, v in match.items()):
                return e['t']
        raise KeyError((what, after, match))

    def nearest_t(t):
        return min(frames, key=lambda f: abs(f['t'] - t))

    def door_frame(lo, hi, deg):
        cand = [f for f in frames if lo <= f['t'] <= hi]
        return min(cand, key=lambda f: abs(f['door_deg'] - deg))

    t_bind, t_rel = ev('bind_committed'), ev('release_committed')
    t_cyl_close = ev('pick_phase', ev('pick_start'), phase='CLOSE')
    t_dr_att = ev('drawer_attach_committed'); t_dr_rel = ev('drawer_release_committed', t_dr_att)
    t_marker = ev('pick_phase', t_dr_rel, phase='APPROACH', task='marker')
    t_pen_lift = ev('pick_phase', t_marker, phase='LIFT')
    t_close_task = ev('pick_phase', t_pen_lift, phase='UNFOLD', task='close')
    t_dc_att = ev('drawer_attach_committed', t_close_task); t_dc_rel = ev('drawer_release_committed', t_dc_att)
    t_bind2, t_rel2 = ev('door_bind2_committed'), ev('door_release2_committed')

    panels = [
        ('(a) 抓持門把並開門', door_frame(t_bind, t_rel, 40.0)),
        ('(b) 移動中夾取茶几上的圓柱', nearest_t(t_cyl_close + 0.3)),
        ('(c) 拉開抽屜', nearest_t(0.5 * (t_dr_att + t_dr_rel))),
        ('(d) 夾取筆狀代理物', nearest_t(t_pen_lift)),
        ('(e) 推回抽屜', nearest_t(0.5 * (t_dc_att + t_dc_rel))),
        ('(f) 回程關門', door_frame(t_bind2, t_rel2, 45.0)),
    ]

    imgs = []
    with tempfile.TemporaryDirectory() as tmp:
        for i, (_, f) in enumerate(panels):
            png = Path(tmp) / f'{i}.png'
            subprocess.run(['ffmpeg', '-nostdin', '-v', 'error', '-y', '-i', str(VIDEO),
                            '-vf', f"select=eq(n\\,{f['n']})", '-vframes', '1', str(png)], check=True)
            a = np.asarray(Image.open(png).convert('RGB'))
            assert a.shape[:2] == (720, 1280), a.shape
            imgs.append(a[CROP_Y[0]:CROP_Y[1], CROP_X[0]:CROP_X[1]])

    h, w = imgs[0].shape[:2]
    fig_w = 6.6
    pan_w = fig_w / 2
    fig_h = 3 * (pan_w * h / w + 0.30)
    fig, axes = plt.subplots(3, 2, figsize=(fig_w, fig_h))
    for ax, (label, _), im in zip(axes.flat, panels, imgs):
        ax.imshow(im)
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_linewidth(.4); s.set_color('.55')
        ax.set_xlabel(label, fontproperties=FONT, fontsize=11, labelpad=3)
    fig.subplots_adjust(left=.005, right=.995, top=.997, bottom=.035, wspace=.03, hspace=.13)
    OUT.mkdir(parents=True, exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(OUT / f'{STEM}.{ext}', dpi=220, facecolor='white')
    plt.close(fig)

    (OUT / f'{STEM}_來源.json').write_text(json.dumps(dict(
        source_video=str(VIDEO.relative_to(ROOT)), source_video_sha256=sha(VIDEO),
        source_meta_sha256=sha(META), events=str((RUN_DIR / 'd2_d2w.json').relative_to(ROOT)),
        record='constrained space, moving manipulation, one completed record (seed 1)',
        replay=meta.get('note'), scope=meta.get('scope'),
        crop=dict(y=CROP_Y, x=CROP_X, reason='overlay bars with internal names removed'),
        panels=[dict(label=l, video_frame=f['n'], sim_t=round(f['t'], 2), door_deg=round(f['door_deg'], 1))
                for l, f in panels]), ensure_ascii=False, indent=1) + '\n')
    print(OUT / f'{STEM}.png')


if __name__ == '__main__':
    main()
