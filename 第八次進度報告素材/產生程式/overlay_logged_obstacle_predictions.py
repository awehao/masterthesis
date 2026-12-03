#!/usr/bin/env python3
"""Add recorded decision-time obstacle forecasts to the existing E0 2-D videos.

Only yield_pred event gm/gv values enter the forecasts. No future walker truth
or offline tracker is used. These are sampled decisions, not continuous logs
of every obstacle passed to the controller. Existing videos remain unchanged.
"""
import argparse
from bisect import bisect_right
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / '第八次進度報告素材/影片/20261130_住宅格局與受限空間'
OUT = ROOT / '第八次進度報告素材/影片/20261203_動態障礙預測'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BG = '#FAFBFC'
ORANGE = (201, 103, 32)
HORIZON = 8.0
WIDTH, HEIGHT = 1280, 720


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def probe(path):
    result = subprocess.run(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
         'stream=width,height,r_frame_rate,nb_frames,duration', '-of', 'json', str(path)],
        capture_output=True, text=True, check=True)
    return json.loads(result.stdout)['streams'][0]


def pix(xy):
    """Registration used by make_logged_house_2d_video.py, in 1280x720 pixels."""
    xy = np.asarray(xy, float)
    limits = [-7.35, 12.95, -5.55, 5.55]
    scale = min(1184 / (limits[1] - limits[0]), 512 / (limits[3] - limits[2]))
    centre = np.array([(limits[0] + limits[1]) / 2, (limits[2] + limits[3]) / 2])
    display = np.stack([xy[..., 1], -xy[..., 0]], axis=-1)
    return np.array([WIDTH / 2, 405.0]) + (display - centre) * [scale, -scale]


def dashed(draw, a, b, colour, width=2):
    a, b = np.asarray(a, float), np.asarray(b, float)
    length = float(np.linalg.norm(b - a))
    if length < 1e-6:
        return
    direction = (b - a) / length
    for start in np.arange(0, length, 10):
        draw.line([tuple(a + start * direction),
                   tuple(a + min(start + 6, length) * direction)], fill=colour, width=width)


class PredictionOverlay:
    def __init__(self, layout):
        self.layout = layout
        self.video = SOURCE / f'E0_格局{layout}_有行人_2D俯視_4倍速.mp4'
        self.source_manifest = self.video.with_suffix('.json')
        self.meta = json.loads(self.source_manifest.read_text())
        run = ROOT / f'evaluation/runs/m8house_d2_unified_{self.meta["run"]}'
        self.log_path, self.event_path = run / 'log.npz', run / 'd2_d2w.json'
        self.yield_path = ROOT / 'evaluation/yield_side.py'
        paths = [self.video, self.source_manifest, self.log_path, self.event_path,
                 self.yield_path, run / 'versions.sha256', Path(__file__).resolve(),
                 ROOT / '第八次進度報告素材/產生程式/make_logged_house_2d_video.py']
        self.hashes = {str(p.relative_to(ROOT)): digest(p) for p in paths}
        for p in [self.log_path, self.event_path]:
            if self.meta['source_hashes'][str(p.relative_to(ROOT))] != digest(p):
                raise ValueError(f'Source changed since the original video: {p}')
        frozen = {}
        for line in (run / 'versions.sha256').read_text().splitlines():
            parts = line.split(maxsplit=1)
            if len(parts) == 2:
                frozen[parts[1].lstrip('*')] = parts[0]
        if frozen['evaluation/yield_side.py'] != digest(self.yield_path):
            raise ValueError('Yield prediction source differs from the recorded run.')
        self.info = probe(self.video)
        assert (int(self.info['width']), int(self.info['height'])) == (WIDTH, HEIGHT)
        numerator, denominator = map(int, self.info['r_frame_rate'].split('/'))
        self.fps = numerator / denominator
        assert self.fps == self.meta['fps']
        self.n_frames = int(self.info['nb_frames'])
        assert self.n_frames == self.meta['n_frames']
        with np.load(self.log_path) as z:
            cols = list(z['cols'])
            t_all = z['L'][:, cols.index('t')]
        requested = np.arange(self.meta['t_start'], self.meta['t_end'] + 1e-6,
                              self.meta['simulation_speed'] / self.fps)
        assert len(requested) == self.n_frames
        ii = np.clip(np.searchsorted(t_all, requested), 0, len(t_all) - 1)
        self.times = t_all[ii]
        data = json.loads(self.event_path.read_text())
        self.events = sorted(
            [e for e in data['events'] if e['what'] in ['yield_pred', 'yield_pred_release']],
            key=lambda e: float(e['t']))
        self.event_times = [float(e['t']) for e in self.events]
        self.predictions = [e for e in self.events if e['what'] == 'yield_pred']
        assert self.predictions
        for e in self.predictions:
            assert np.isfinite([*e['gm'], *e['gv'], e['t']]).all()
        self.fonts = {s: ImageFont.truetype(FONT, s) for s in [15, 16, 18]}
        self.active_frames = 0
        self.output = OUT / f'E0_格局{layout}_2D_動態障礙決策預測_4倍速.mp4'

    def active(self, t):
        index = bisect_right(self.event_times, t + 1e-6) - 1
        if index < 0:
            return None
        e = self.events[index]
        age = max(0.0, t - float(e['t']))
        if e['what'] != 'yield_pred' or age >= HORIZON:
            return None
        return e, age

    def paint(self, frame, frame_index):
        t = float(self.times[frame_index])
        image = frame.convert('RGBA')
        d = ImageDraw.Draw(image)
        # Remove the old run-number subtitle, preserving the original title/map.
        d.rectangle((30, 65, 1250, 98), fill=BG)
        d.text((36, 68), '移動中操作 M｜綠：行人實際位置｜橘：決策時刻的等速預測',
               font=self.fonts[18], fill='#516172')
        d.rectangle((32, 145, 1248, 163), fill=BG)
        d.rectangle((32, 650, 1248, 675), fill=BG)
        d.text((36, 653), '淡化圓圈顯示未來位置；依已記錄的會車決策更新，每筆最多顯示 8 秒。',
               font=self.fonts[16], fill='#6B7076')
        active = self.active(t)
        if active is None:
            d.text((36, 145), '目前無有效的決策預測快照', font=self.fonts[15], fill='#7A838B')
            return image.convert('RGB')
        self.active_frames += 1
        e, age = active
        m, v = np.array(e['gm']), np.array(e['gv'])
        remaining = HORIZON - age
        leads = [float(s) for s in [2, 4, 6, 8] if s <= remaining + 1e-7]
        if not leads or remaining - leads[-1] > 0.35:
            leads.append(remaining)
        # Advance the ORIGINAL decision's CV forecast, without refreshing it
        # from subsequent positions. The + labels are relative to this frame.
        current = pix(m + age * v)
        endpoint = pix(m + HORIZON * v)
        layer = Image.new('RGBA', image.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        dashed(ld, current, endpoint, (*ORANGE, 220), 3)
        radius = 0.25 * min(1184 / 20.3, 512 / 11.1)
        labels = []
        for lead in reversed(leads):
            x, y = pix(m + (age + lead) * v)
            opacity = int(200 - 105 * lead / HORIZON)
            ld.ellipse((x-radius, y-radius, x+radius, y+radius),
                       fill=(*ORANGE, int(65 - 35 * lead / HORIZON)),
                       outline=(*ORANGE, opacity), width=2)
            labels.append((lead, np.array([x+radius+5, y])))
        # Put time labels beside the circles and after all fills so circles
        # cannot cover the text. Omit crowded intermediate labels.
        chosen = []
        for lead, position in reversed(labels):
            if not chosen or np.linalg.norm(position - chosen[-1][1]) >= 19:
                chosen.append((lead, position))
        if chosen and chosen[-1][0] != labels[0][0]:
            farthest = labels[0]
            if len(chosen) > 1 and np.linalg.norm(farthest[1] - chosen[-1][1]) < 19:
                chosen.pop()
            if np.linalg.norm(farthest[1] - chosen[-1][1]) >= 15:
                chosen.append(farthest)
        for lead, position in chosen:
            label = f'+{lead:.0f} s' if abs(lead - round(lead)) < .05 else f'+{lead:.1f} s'
            ld.text(tuple(position), label, anchor='lm', font=self.fonts[15],
                    fill=(*ORANGE, 235), stroke_width=2, stroke_fill=(250, 251, 252, 230))
        x, y = current
        ld.ellipse((x-4, y-4, x+4, y+4), fill=(*ORANGE, 245), outline='white', width=1)
        direction = endpoint - current
        length = np.linalg.norm(direction)
        if length > 12:
            u = direction / length
            n = np.array([-u[1], u[0]])
            ld.polygon([tuple(endpoint), tuple(endpoint - 9*u + 4*n),
                        tuple(endpoint - 9*u - 4*n)], fill=(*ORANGE, 205))
        image = Image.alpha_composite(image, layer)
        d = ImageDraw.Draw(image)
        event_task_time = float(e['t']) - self.meta['t_start']
        d.text((36, 145),
               f'預測起算：任務 {event_task_time:.1f} s｜距該次決策 {age:.1f} s｜標註為距目前畫面的未來時間',
               font=self.fonts[15], fill='#A25823')
        return image.convert('RGB')

    def preview(self):
        # A frame just after the first logged forecast is enough to review the
        # coordinate registration, circle direction, labels and source timing.
        target = float(self.predictions[0]['t']) + 0.4
        frame_index = min(int(np.searchsorted(self.times, target)), self.n_frames - 1)
        raw = subprocess.run(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-ss',
             str(frame_index / self.fps), '-i', str(self.video), '-frames:v', '1',
             '-f', 'rawvideo', '-pix_fmt', 'rgb24', 'pipe:1'],
            capture_output=True, check=True).stdout
        assert len(raw) == WIDTH * HEIGHT * 3
        image = self.paint(Image.frombytes('RGB', (WIDTH, HEIGHT), raw), frame_index)
        path = OUT / f'E0_格局{self.layout}_動態障礙決策預測_預覽.png'
        if path.exists():
            raise FileExistsError(path)
        image.save(path)
        print(f'preview {path}', flush=True)

    def render(self):
        if self.output.exists():
            raise FileExistsError(self.output)
        decoder = subprocess.Popen(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-threads', '1', '-i',
             str(self.video), '-f', 'rawvideo', '-pix_fmt', 'rgb24', 'pipe:1'], stdout=subprocess.PIPE)
        encoder = subprocess.Popen(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n', '-f', 'rawvideo',
             '-pix_fmt', 'rgb24', '-s', f'{WIDTH}x{HEIGHT}', '-r', str(self.fps),
             '-i', 'pipe:0', '-an', '-c:v', 'libx264', '-threads', '2', '-preset',
             'fast', '-crf', '19', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
             str(self.output)], stdin=subprocess.PIPE)
        self.active_frames = 0
        try:
            for i in range(self.n_frames):
                raw = decoder.stdout.read(WIDTH * HEIGHT * 3)
                if len(raw) != WIDTH * HEIGHT * 3:
                    raise RuntimeError(f'Unexpected decoder EOF at frame {i}')
                frame = self.paint(Image.frombytes('RGB', (WIDTH, HEIGHT), raw), i)
                encoder.stdin.write(frame.tobytes())
                if i % 500 == 0:
                    print(f'layout {self.layout}: {i}/{self.n_frames}', flush=True)
            assert not decoder.stdout.read(1), 'Unexpected extra source frames'
            encoder.stdin.close()
            decoder.stdout.close()
            if decoder.wait() != 0 or encoder.wait() != 0:
                raise RuntimeError('ffmpeg failed')
        except BaseException:
            decoder.terminate()
            encoder.terminate()
            decoder.wait()
            encoder.wait()
            raise
        info = probe(self.output)
        assert int(info['nb_frames']) == self.n_frames
        self.check_sources()
        manifest = dict(
            run=self.meta['run'], layout=self.layout,
            source_video=str(self.video.relative_to(ROOT)), source_hashes=self.hashes,
            source_unchanged=True, fps=self.fps,
            simulation_speed=self.meta['simulation_speed'], n_frames=self.n_frames,
            t_start=self.meta['t_start'], t_end=self.meta['t_end'],
            model='p(t_event + tau) = gm_event + tau * gv_event',
            event_source='d2_d2w.json.events: yield_pred (gm, gv, global t)',
            snapshot_horizon_s=HORIZON, future_circle_spacing_s=2,
            circle_radius_m=0.25,
            circle_radius_note='Nominal visualization radius, matching YieldSide.R_MIN; not uncertainty.',
            n_prediction_snapshots=len(self.predictions), active_frames=self.active_frames,
            predictions=self.predictions,
            limitations=[
                'Only logged decision-change events are available, not continuous all-obstacle forecasts.',
                'Each original forecast is advanced until 8 seconds, the next decision, or release.',
                'Forecasts use the recorded rounded gm/gv; no future walker truth enters the model.',
                'Green walkers and robot motions are the original recorded video.',
                'Snapshot fades indicate future time, not calibrated prediction uncertainty.',
                'Original experiment uses ideal attachments.'])
        self.output.with_suffix('.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        print(f'wrote {self.output}, forecast frames={self.active_frames}', flush=True)

    def check_sources(self):
        for name, value in self.hashes.items():
            if digest(ROOT / name) != value:
                raise RuntimeError(f'Source changed during rendering: {name}')


def merge(overlays):
    output = OUT / 'E0_格局A與B_2D_動態障礙決策預測_4倍速.mp4'
    if output.exists():
        raise FileExistsError(output)
    # Keep the original synchronized mission-relative playback. Layout B is
    # shorter and holds its final frame until layout A finishes.
    subprocess.run(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n',
         '-i', str(overlays[0].output), '-i', str(overlays[1].output),
         '-filter_complex', '[0:v][1:v]hstack=inputs=2:shortest=0[v]',
         '-map', '[v]', '-an', '-c:v', 'libx264', '-threads', '2', '-preset',
         'fast', '-crf', '19', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(output)],
        check=True)
    info = probe(output)
    assert int(info['nb_frames']) == max(x.n_frames for x in overlays)
    assert (int(info['width']), int(info['height'])) == (2 * WIDTH, HEIGHT)
    output.with_suffix('.json').write_text(json.dumps(dict(
        inputs=[str(o.output.relative_to(ROOT)) for o in overlays],
        input_sha256=[digest(o.output) for o in overlays],
        alignment='Same mission-relative time at 4x; shorter B holds final frame.',
        n_frames=int(info['nb_frames']), resolution=[2 * WIDTH, HEIGHT], fps=25,
        prediction_scope='Recorded decision-time constant-velocity forecast snapshots.'),
        ensure_ascii=False, indent=2))
    print(f'wrote {output}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--preview', action='store_true')
    ap.add_argument('--layout', choices=['A', 'B', 'both'], default='both')
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    overlays = [PredictionOverlay(x) for x in (['A', 'B'] if args.layout == 'both' else [args.layout])]
    for overlay in overlays:
        if args.preview:
            overlay.preview()
        else:
            overlay.render()
    if len(overlays) == 2 and not args.preview:
        merge(overlays)


if __name__ == '__main__':
    main()
