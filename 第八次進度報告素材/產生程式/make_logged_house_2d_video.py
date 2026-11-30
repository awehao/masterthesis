#!/usr/bin/env python3
"""2-D video from measured Isaac states; no simulation or control rerun."""
import argparse
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ammr_wholebody_mpc'))
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
INK, BLUE, RED, GREEN = '#263545', '#236D91', '#B34841', '#648B70'
LINKS = ['link_base', 'link1', 'link2', 'link3', 'link4', 'link5',
         'link6', 'link_eef', 'link_tcp']


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rz(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def box(center, size, angle=0):
    return (np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
            * np.asarray(size[:2]) / 2) @ rz(angle).T + np.asarray(center[:2])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=int, required=True)
    ap.add_argument('--scene', type=Path, required=True)
    ap.add_argument('--title', required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--speed', type=float, default=4)
    ap.add_argument('--preview', action='store_true')
    args = ap.parse_args()
    if args.out.exists():
        raise FileExistsError(f'不覆寫既有檔案：{args.out}')
    rd = ROOT / f'evaluation/runs/m8house_d2_unified_{args.run}'
    scene_path = args.scene.resolve()
    scene = json.loads(scene_path.read_text())
    result = json.loads((rd / 'result.json').read_text())
    control = json.loads((rd / 'd2_d2w.json').read_text())
    obstacles_path = ROOT / scene['obstacles']['path']
    obstacles = json.loads(obstacles_path.read_text())
    door_path, drawer_path = ROOT / scene['door']['asset'], ROOT / scene['drawer']['asset']
    door, drawer = yaml.safe_load(door_path.read_text()), yaml.safe_load(drawer_path.read_text())
    urdf = ROOT / 'evaluation/models/omni_bot_manip.urdf'
    sources = [rd / 'log.npz', rd / 'result.json', rd / 'd2_d2w.json',
               scene_path, obstacles_path, door_path, drawer_path, urdf]
    hashes = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    frozen = {}
    for line in (rd / 'versions.sha256').read_text().splitlines():
        parts = line.split(maxsplit=1)
        if len(parts) == 2:
            frozen[parts[1].lstrip('*')] = parts[0]
    for p in (scene_path, obstacles_path, urdf):
        rel = str(p.relative_to(ROOT))
        if frozen.get(rel) != digest(p):
            raise ValueError(f'來源與該趟凍結不符：{rel}')
    z = np.load(rd / 'log.npz')
    rows, cols = z['L'], list(z['cols'])
    t_all = rows[:, cols.index('t')]
    events = control['events']
    start = next(float(e['t']) for e in events if e['what'] == 'd2_takeover')
    end = next((float(e['t']) for e in reversed(events) if e['what'] == 'world_end'), float(t_all[-1]))
    times = np.arange(start, end + 1e-6, args.speed / args.fps)
    if args.preview:
        times = np.array([start + (end - start) * .33])
    ii = np.clip(np.searchsorted(t_all, times), 0, len(rows) - 1)
    width, height = 1280, 720
    fonts = {s: ImageFont.truetype(FONT, s) for s in (16, 18, 21, 31)}
    # Same map orientation and scale for both E0 layouts: (world_y, -world_x).
    limits = [-7.35, 12.95, -5.55, 5.55]
    scale = min(1184 / (limits[1] - limits[0]), 512 / (limits[3] - limits[2]))
    origin = np.array([width / 2, 405.0])
    centre = np.array([(limits[0] + limits[1]) / 2, (limits[2] + limits[3]) / 2])

    def pix(points):
        p = np.asarray(points, float)
        display = np.stack([p[..., 1], -p[..., 0]], axis=-1)
        return origin + (display - centre) * np.array([scale, -scale])

    def poly(draw, pts, fill, outline=None, stroke=1):
        points = [tuple(p) for p in pix(pts)]
        draw.polygon(points, fill=fill)
        if outline:
            draw.line(points + points[:1], fill=outline, width=stroke, joint='curve')

    def dot(draw, p, rad, fill, outline=None):
        x, y = pix(p)
        draw.ellipse((x - rad, y - rad, x + rad, y + rad), fill=fill, outline=outline, width=2)

    def label(draw, p, text, colour=INK):
        x, y = pix(p)
        draw.text((x, y), text, fill=colour, font=fonts[16], anchor='mm',
                  stroke_width=3, stroke_fill='#FAFBFC')

    background = Image.new('RGB', (width, height), '#FAFBFC')
    d = ImageDraw.Draw(background)
    d.text((34, 21), args.title, font=fonts[31], fill=INK)
    d.text((36, 65), f'Isaac 第 {args.run} 趟狀態紀錄重繪｜移動中操作 M｜圓柱種子 1', font=fonts[18], fill='#607080')
    for o in scene['walls']:
        poly(d, box(o['c'], o['s']), '#535E68')
    for o in scene['furniture']:
        poly(d, box(o['c'], o['s']), '#C7DCE7' if o['name'] == 'coffee_table' else '#E0E5E9', '#8C979F')
    lo, hi = door['wall']['extent_x']
    wall_t, gap = door['wall']['thickness'], door['frame_clear_width']
    for a, b in [(lo, -door['wall'].get('hinge_side_recess', 0)), (gap, hi)]:
        poly(d, box([(a + b) / 2, wall_t / 2], [b - a, wall_t]), '#535E68')
    for o in obstacles['static_unknown']:
        extra = o['name'].startswith('unknown_c')
        poly(d, box([o['x'], o['y']], o['size'], math.radians(o['yaw_deg'])),
             '#E3A06B' if extra else '#A9B0B6', '#AD5C27' if extra else '#68737C', 2 if extra else 1)
    dr_pose = result['drawer']['pose_true']
    dr_R = rz(math.radians(dr_pose[2]))

    def drawer_part(c, size, opening=0):
        return (box(c, size) + np.array([0.0, -opening])) @ dr_R.T + np.array(dr_pose[:2])

    for _, c, s in drawer['cabinet']:
        poly(d, drawer_part(c, s), '#C7DCE7', BLUE)
    for name, text in [('coffee_table', '茶几'), ('bed', '床'), ('sofa', '沙發')]:
        o = next(o for o in scene['furniture'] if o['name'] == name)
        label(d, o['c'][:2], text)
    label(d, [-3.7, -3.2], '起始房')
    label(d, [-3.7, 5.7], '客廳')
    label(d, [0, 11.65], '取物區')
    label(d, dr_pose[:2], '抽屜')
    d.text((36, 678), '藍：底盤與軌跡　紅：手臂 FK　綠：行人　棕：門扇　紫：圓柱　橘紅：筆', font=fonts[16], fill=INK)
    d.text((1245, 678), f'模擬時間 {args.speed:g}×｜非即時實驗', font=fonts[16], fill='#607080', anchor='ra')
    walker_log = np.array((result.get('walkers') or {}).get('log', []), float)
    drawer_log = np.array(result['drawer']['log'], float)
    bin_log = np.array((result.get('bin') or {}).get('log', []), float)
    objects = (result.get('bin') or {}).get('objs', [])
    wk_spec = {w['name']: w for w in obstacles['walkers']}
    wk_names = (result.get('walkers') or {}).get('names', [])
    kinematics = WholeBodyKinematics.from_urdf_file(str(urdf), [f'joint{i}' for i in range(1, 7)])
    task_marks = []
    mapping = {'d2_takeover': '導航接近門', 'app_start': '接近與抓持門把',
               'bind_committed': '全身協同開門', 'pass_start': '放手、退出與穿門',
               'pick_start': '茶几圓柱取放／後續取物', 'pick_dr_start': '抽屜操作與取筆',
               'pick_dr_closed': '回程推門與關門', 'pick_door_closed': '返回起點',
               'settled_verified': '任務結束／停穩'}
    n_bin = 0
    for e in events:
        if e['what'] in mapping:
            task_marks.append((float(e['t']), mapping[e['what']]))
        if e['what'] == 'pick_binned':
            n_bin += 1
            task_marks.append((float(e['t']), '前往抽屜取筆' if n_bin == 1 else '關閉抽屜'))
    task_marks.sort()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    proc = None
    if not args.preview:
        proc = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n',
                                 '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{width}x{height}',
                                 '-r', str(args.fps), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
                                 '-threads', '2', '-preset', 'fast', '-crf', '20',
                                 '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(args.out)], stdin=subprocess.PIPE)
    trail = []
    for number, i in enumerate(ii):
        row, t = rows[i], float(t_all[i])
        q = np.array([row[cols.index(f'q{k}')] for k in range(9)])
        phi = math.radians(float(row[cols.index('door_deg')]))
        image = background.copy()
        d = ImageDraw.Draw(image)
        if not args.preview:
            trail.append(tuple(pix(q[:2])))
        else:
            trail = [tuple(p) for p in pix(rows[(t_all >= start) & (t_all <= t), 1:3][::20])]
        if len(trail) > 1:
            d.line(trail, fill='#A9C7D7', width=2)
        opening = float(np.interp(t, drawer_log[:, 0], drawer_log[:, 1]))
        for name, c, s in drawer['drawer']['body']:
            poly(d, drawer_part(c, s, opening), '#D6B891', '#9C7750')
        length, thick = door['leaf']['length'], door['leaf']['thickness']
        poly(d, box([length / 2, thick / 2], [length, thick]) @ rz(-phi).T, '#AE7B4C', '#80552F', 2)
        dot(d, [0, 0], 3, '#80552F')
        if walker_log.size:
            for j, name in enumerate(wk_names):
                p = [np.interp(t, walker_log[:, 0], walker_log[:, 1 + 2*j + k]) for k in range(2)]
                dot(d, p, float(wk_spec[name]['radius']) * scale, '#88AE92', GREEN)
        # Base is the recorded robot's radius-0.30 m circular footprint.
        dot(d, q[:2], .30 * scale, '#3B85AA', BLUE)
        forward = q[:2] + .26 * np.array([math.cos(q[2]), math.sin(q[2])])
        d.line([tuple(pix(q[:2])), tuple(pix(forward))], fill='#FFFFFF', width=3)
        points = np.array([kinematics.fk(q[3:], link)[:3, 3] for link in LINKS])
        points[:, :2] = points[:, :2] @ rz(q[2]).T + q[:2]
        d.line([tuple(p) for p in pix(points[:, :2])], fill=RED, width=5, joint='curve')
        for p in points[1::2, :2]:
            dot(d, p, 3, RED)
        dot(d, points[-1, :2], 4, '#F7D66C', '#94682D')
        if bin_log.size:
            for j, obj in enumerate(objects):
                p = [np.interp(t, bin_log[:, 0], bin_log[:, 4+7*j+k]) for k in range(2)]
                dot(d, p, 4, '#995DB0' if obj.endswith('cyl') else '#E45C46', '#FFFFFF')
        stage = next((s for et, s in reversed(task_marks) if et <= t), '任務初始化')
        d.rounded_rectangle((34, 104, 1246, 143), 8, fill='#EAF0F4')
        d.text((48, 110), stage, font=fonts[21], fill=INK)
        d.text((1228, 112), f'任務 {t-start:6.1f} s　門角 {math.degrees(phi):5.1f}°　抽屜 {opening:.2f} m',
               font=fonts[18], fill=BLUE, anchor='ra')
        if args.preview:
            image.save(args.out)
        else:
            proc.stdin.write(image.tobytes())
        if number % 250 == 0:
            print(f'run {args.run}: {number}/{len(ii)} frames, t={t:.2f}', flush=True)
    if proc:
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError('ffmpeg 編碼失敗')
    if not all(digest(ROOT / p) == h for p, h in hashes.items()):
        raise RuntimeError('來源檔案在算圖期間有變更')
    manifest = dict(run=args.run, title=args.title, scene=str(scene_path.relative_to(ROOT)),
                    source_hashes=hashes, source_unchanged=True,
                    geometry='Registered scene; actual recorded drawer pose; articulated arm FK from measured joints.',
                    trajectory='Measured Isaac states; no simulation or control rerun.',
                    plot_coordinates=['world_y', '-world_x'], t_start=start, t_end=end,
                    fps=args.fps, simulation_speed=args.speed, n_frames=len(ii),
                    limitations=['Selected seed-1 successful example, not a success-rate estimate.',
                                 'Recorded experiment used ideal attachments.'])
    args.out.with_suffix('.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    print(f'wrote {args.out}', flush=True)


if __name__ == '__main__':
    main()
