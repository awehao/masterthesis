#!/usr/bin/env python3
"""N1 導航錄檔重繪：動態障礙的等速預測殘影（2D 俯視，左全景＋右跟車放大）。

資料全部取自該趟 rosbag（Gazebo）：
  /odom                 底盤真值位姿（gz 無漂移里程計，與 analyze.py 碰撞判定同源）
  /model/dyn_obs_*/pose 行人真值位置
  /gmpc/obstacles       追蹤器當下交給 CBF 的障礙表面點與速度 [PX, PY, r, VX, VY]
  /gmpc/tracks_debug    全部追蹤（含尚未確認者），每筆 12 欄
  /gmpc/static_obstacles 交給 CBF 的靜止點（地圖最近牆點＋未確認為移動的追蹤表面點，v=0、不外推）
  /plan                 全域路徑
預測殘影＝表面點依等速模型外推 o(τ)=o+τv（gmpc.py _build_cbf_horizon 同式，N=20、dt=0.05 s）。
綠色虛線圈＝該行人 0.95 s 後的實際位置，是事後對照，控制器當時看不到。
不重算追蹤、不改控制程式；需在 ROS 環境下執行（rosbag2_py）。

用法：make_n1_prediction_2d_video.py <bag 目錄> <情境 yaml> <輸出 mp4> [--speed 2] [--fps 25]
"""
import argparse
import hashlib
import json
import math
import re
import subprocess
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / 'src/ammr_bringup'
FONT_R = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
FONT_M = '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc'
TC = 3                                   # ttc 內繁中字面

# 與 make_logged_house_2d_video.py／overlay_logged_obstacle_predictions.py 同一套色
BG, INK, MUTED = '#FAFBFC', '#263545', '#5B6773'
BLUE, BLUE_F, TRAIL = '#236D91', '#3B85AA', '#A9C7D7'
GREEN, GREEN_F = '#648B70', '#88AE92'
ORANGE = (201, 103, 32)
WALL, UNKNOWN_F, UNKNOWN_E, BAR = '#535E68', '#A9B0B6', '#68737C', '#EAF0F4'
PURPLE = (142, 91, 166)

W, H = 1280, 720
OV_BOX = (34, 100, 624, 690)             # 左：全景
ZM_BOX = (646, 100, 1246, 536)           # 右：跟車放大
ZM_S = 120.0                             # 放大窗 px/m
ROBOT_R = 0.30                           # analyze.py ROBOT_RADIUS_M
DT, N = 0.05, 20                         # gmpc_params.yaml
TAUS = (0.25, 0.50, 0.75, (N - 1) * DT)  # 殘影時刻；最後一格＝預測時域最後一步 0.95 s
T_LOOK = (N - 1) * DT


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def rgba(c, a):
    if isinstance(c, str):
        c = tuple(int(c[i:i + 2], 16) for i in (1, 3, 5))
    return (*c, int(round(255 * a)))


def read_bag(bag):
    r = SequentialReader()
    r.open(StorageOptions(uri=str(bag), storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    od, tr, ob, st, pl, peds = [], [], [], [], [], {}
    while r.has_next():
        topic, data, tns = r.read_next()
        want = topic in ('/odom', '/gmpc/tracks_debug', '/gmpc/obstacles', '/gmpc/static_obstacles', '/plan') or \
            (topic.startswith('/model/dyn_obs_') and topic.endswith('/pose'))
        if not want:
            continue
        m = deserialize_message(data, get_message(types[topic]))
        t = tns / 1e9
        if topic == '/odom':
            p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            od.append((t, p.x, p.y, yaw, math.hypot(v.x, v.y)))
        elif topic == '/gmpc/tracks_debug':
            a = np.asarray(m.data, float)
            tr.append((t, a.reshape(-1, 12) if a.size else np.zeros((0, 12))))
        elif topic == '/gmpc/obstacles':
            a = np.asarray(m.data, float)
            ob.append((t, a.reshape(-1, 5) if a.size else np.zeros((0, 5))))
        elif topic == '/gmpc/static_obstacles':
            a = np.asarray(m.data, float)
            st.append((t, a.reshape(-1, 5) if a.size else np.zeros((0, 5))))
        elif topic == '/plan':
            pl.append((t, np.array([[ps.pose.position.x, ps.pose.position.y] for ps in m.poses])))
        else:
            name = topic.split('/')[2]
            peds.setdefault(name, []).append((t, m.pose.position.x, m.pose.position.y))
    od = np.array(od)
    peds = {k: np.array(v) for k, v in peds.items()}
    return od, tr, ob, st, pl, peds


def latest(seq, t):
    """seq: [(t, payload)] 時間遞增；回傳 t 以前最後一筆。"""
    lo, hi = 0, len(seq)
    while lo < hi:
        mid = (lo + hi) // 2
        if seq[mid][0] <= t:
            lo = mid + 1
        else:
            hi = mid
    return seq[lo - 1][1] if lo else None


def interp_xy(arr, t):
    return np.array([np.interp(t, arr[:, 0], arr[:, 1]), np.interp(t, arr[:, 0], arr[:, 2])])


def clusters(ob):
    """/gmpc/obstacles 依速度分群（同一追蹤的表面點共用同一速度）。"""
    out = []
    if ob is None or not len(ob):
        return out
    key = np.round(ob[:, 3:5], 5)
    for k in np.unique(key, axis=0):
        sel = np.all(key == k, axis=1)
        out.append((ob[sel, :2], ob[sel][0, 3:5]))
    return out


def load_scene(scen_yaml):
    Y = yaml.safe_load(open(scen_yaml))
    meta = json.load(open(str(scen_yaml)[:-5] + '_meta.json'))
    lay = meta['layout']
    my = yaml.safe_load(open(BRINGUP / 'maps' / f'{lay}.yaml'))
    f = open(BRINGUP / 'maps' / my['image'], 'rb'); f.readline(); ln = f.readline()
    while ln.startswith(b'#'):
        ln = f.readline()
    w, h = map(int, ln.split()); f.readline()
    img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    sdf = open(BRINGUP / 'worlds' / f'{lay}.sdf').read()
    size = {}
    for mm in re.finditer(r'<model name="(unknown_obs_\d+)">(.*?)</model>', sdf, re.S):
        bx = re.search(r'<box><size>([\d.]+) ([\d.]+)', mm.group(2))
        cy = re.search(r'<cylinder><radius>([\d.]+)', mm.group(2))
        size[mm.group(1)] = ('box', float(bx.group(1)), float(bx.group(2))) if bx else ('cyl', float(cy.group(1)))
    unknown = []
    for u in Y.get('unknown_static') or []:
        s = size[u['name']]
        if s[0] == 'cyl':
            unknown.append(('cyl', (u['x'], u['y']), s[1]))
        else:
            c, sn = math.cos(u['yaw']), math.sin(u['yaw'])
            pts = [(u['x'] + c * dx - sn * dy, u['y'] + sn * dx + c * dy)
                   for dx, dy in ((-s[1] / 2, -s[2] / 2), (s[1] / 2, -s[2] / 2), (s[1] / 2, s[2] / 2), (-s[1] / 2, s[2] / 2))]
            unknown.append(('box', pts, None))
    radius = {d['name']: float(d['radius']) for d in Y['dynamic_obstacles']}
    return dict(img=img, res=my['resolution'], origin=my['origin'][:2], unknown=unknown,
                radius=radius, meta=meta, layout=lay)


class View:
    """世界 → 面板像素。底圖以 S px/m 預先畫好整張地圖，逐格只裁切。"""

    def __init__(self, scene, S, pad=6.0):
        self.S = S
        r, (ox, oy) = scene['res'], scene['origin']
        h, w = scene['img'].shape
        self.X0, self.Y1 = ox - pad, oy + h * r + pad
        Wm, Hm = w * r + 2 * pad, h * r + 2 * pad
        base = Image.new('RGBA', (int(Wm * S), int(Hm * S)), BG)
        occ = (scene['img'] < 128)
        mask = Image.fromarray((occ * 255).astype(np.uint8)).resize((int(w * r * S), int(h * r * S)), Image.NEAREST)
        wall = Image.new('RGBA', mask.size, WALL)
        base.paste(wall, (int(pad * S), int(pad * S)), mask)
        d = ImageDraw.Draw(base)
        for kind, geo, rad in scene['unknown']:
            if kind == 'cyl':
                u, v = self.uv(geo)
                d.ellipse((u - rad * S, v - rad * S, u + rad * S, v + rad * S), fill=UNKNOWN_F, outline=UNKNOWN_E, width=1)
            else:
                d.polygon([self.uv(p) for p in geo], fill=UNKNOWN_F, outline=UNKNOWN_E)
        self.base = base

    def uv(self, p):
        return ((p[0] - self.X0) * self.S, (self.Y1 - p[1]) * self.S)

    def window(self, cx, cy, pw, ph):
        u, v = self.uv((cx, cy))
        u0, v0 = int(round(u - pw / 2)), int(round(v - ph / 2))
        self.off = (u0, v0)
        return self.base.crop((u0, v0, u0 + pw, v0 + ph))

    def px(self, p):
        u, v = self.uv(p)
        return (u - self.off[0], v - self.off[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('scenario'); ap.add_argument('out')
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--arrival', type=float, default=None, help='analyze.py arrival_time_s（自首次 /plan 起）')
    ap.add_argument('--title', default='導航比較　多房間布局・行人穿越・種子 11')
    ap.add_argument('--method', default='本研究配置（雷射追蹤＋CBF）')
    ap.add_argument('--preview', type=float, default=None, help='只輸出該時刻一張 png')
    a = ap.parse_args()

    scene = load_scene(a.scenario)
    od, tracks, obs, stat, plans, peds = read_bag(a.bag)
    t_plan0 = plans[0][0]
    goal = np.array(scene['meta']['goal'])
    if a.arrival is None:                # 同 analyze.py：首次 /plan 後進入目標 0.30 m
        d = np.hypot(od[:, 1] - goal[0], od[:, 2] - goal[1])
        k = np.where((od[:, 0] >= t_plan0) & (d < 0.30))[0]
        a.arrival = od[k[0], 0] - t_plan0 if len(k) else od[-1, 0] - t_plan0
    t0, t1 = t_plan0 - 1.0, t_plan0 + a.arrival + 2.5

    # 全景範圍：路徑＋起訖＋行程中行人
    pts = [od[(od[:, 0] >= t0) & (od[:, 0] <= t1), 1:3], np.array([scene['meta']['start'], goal])]
    for nm, arr in peds.items():
        s = arr[(arr[:, 0] >= t0) & (arr[:, 0] <= t1), 1:3]
        if len(s):
            pts.append(s)
    P = np.vstack(pts)
    lo, hi = P.min(0) - 1.2, P.max(0) + 1.2
    ow, oh = OV_BOX[2] - OV_BOX[0], OV_BOX[3] - OV_BOX[1]
    span = max(hi[0] - lo[0], (hi[1] - lo[1]) * ow / oh)
    ov_S = ow / span
    ov_c = (lo + hi) / 2
    ov = View(scene, ov_S)
    zm = View(scene, ZM_S)
    zw, zh = ZM_BOX[2] - ZM_BOX[0], ZM_BOX[3] - ZM_BOX[1]

    fR = {s: ImageFont.truetype(FONT_R, s, index=TC) for s in (14, 15, 16, 18)}
    fM = {s: ImageFont.truetype(FONT_M, s, index=TC) for s in (19, 21, 30)}

    # 靜態外框
    frame0 = Image.new('RGB', (W, H), BG)
    d0 = ImageDraw.Draw(frame0)
    d0.text((34, 16), a.title, font=fM[30], fill=INK)
    d0.text((34, 60), a.method + '｜綠：行人實際位置｜橘：交給 CBF 的移動障礙與等速預測｜紫：交給 CBF 的靜止點', font=fR[18], fill=MUTED)
    # 圖例（右下）
    lx, ly = ZM_BOX[0], 584
    def sw_circle(x, y, fill, outline, dash=False):
        if dash:
            for k in range(12):
                a0 = k * 30
                d0.arc((x - 7, y - 7, x + 7, y + 7), a0, a0 + 18, fill=outline, width=2)
        else:
            d0.ellipse((x - 7, y - 7, x + 7, y + 7), fill=fill, outline=outline, width=2)
    items = [
        (lambda x, y: sw_circle(x, y, BLUE_F, BLUE), '底盤（真值）'),
        (lambda x, y: sw_circle(x, y, GREEN_F, GREEN), '行人（真值）'),
        (lambda x, y: [d0.ellipse((x - 3 + dx, y - 3, x + 3 + dx, y + 3), fill=ORANGE) for dx in (-5, 3)], '移動障礙表面點（追蹤確認）'),
        (lambda x, y: [d0.ellipse((x - 3 + dx, y - 3, x + 3 + dx, y + 3), fill=rgba(ORANGE, al)[:3]) for dx, al in ((-6, .25), (0, .5), (6, .8))], f'等速預測 +0.25～+{T_LOOK:.2f} s'),
        (lambda x, y: sw_circle(x, y, None, GREEN, dash=True), f'行人 {T_LOOK:.2f} s 後實際位置（事後對照）'),
        (lambda x, y: [d0.ellipse((x - 3 + dx, y - 3, x + 3 + dx, y + 3), fill=PURPLE) for dx in (-5, 3)], '靜止點（v＝0，不外推）'),
        (lambda x, y: d0.rectangle((x - 7, y - 6, x + 7, y + 6), fill=UNKNOWN_F, outline=UNKNOWN_E), '地圖上沒有的靜態障礙'),
    ]
    for i, (sw, txt) in enumerate(items):
        col, row = i % 2, i // 2
        x, y = lx + 10 + col * 300, ly + 2 + row * 26
        sw(x, y + 9)
        d0.text((x + 18, y), txt, font=fR[15], fill=INK)
    d0.text((34, 698), f'Gazebo 錄檔重繪（不重跑模擬）｜預測時域 {N} 步 × {DT:.2f} s', font=fR[14], fill=MUTED)
    d0.text((W - 34, 698), f'模擬時間 {a.speed:g}×', font=fR[14], fill=MUTED, anchor='ra')

    ped_names = sorted(peds)
    trail_od = od[(od[:, 0] >= t0) & (od[:, 0] <= t1)]
    zc = None

    def draw_dynamic(view, img, t, big):
        lay = Image.new('RGBA', img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        S = view.S
        pl = latest(plans, t)
        if pl is not None and len(pl) > 1:
            q = [view.px(p) for p in pl]
            for i in range(0, len(q) - 1, 2):
                d.line([q[i], q[i + 1]], fill=rgba(BLUE, .45), width=2)
        tr = trail_od[trail_od[:, 0] <= t]
        if len(tr) > 1:
            d.line([view.px(p) for p in tr[::3, 1:3]], fill=rgba(TRAIL, 1), width=3 if big else 2, joint='curve')
        # 行人真值與 0.95 s 後實際位置
        for nm in ped_names:
            arr = peds[nm]
            if t < arr[0, 0]:
                continue
            rad = scene['radius'].get(nm, .25) * S
            fu = interp_xy(arr, t + T_LOOK)
            u, v = view.px(fu)
            for k in range(16):
                d.arc((u - rad, v - rad, u + rad, v + rad), k * 22.5, k * 22.5 + 12, fill=rgba(GREEN, .8), width=2 if big else 1)
            u, v = view.px(interp_xy(arr, t))
            d.ellipse((u - rad, v - rad, u + rad, v + rad), fill=rgba(GREEN_F, 1), outline=rgba(GREEN, 1), width=2)
        # 交給 CBF 的靜止點（v=0，不外推）
        sd = latest(stat, t)
        if sd is not None and len(sd):
            sr = 2.6 if big else 1.4
            for p in sd[:, :2]:
                u, v = view.px(p)
                d.ellipse((u - sr, v - sr, u + sr, v + sr), fill=rgba(PURPLE, .9))
        # 交給 CBF 的障礙點與等速預測殘影
        labels = []
        for pts, vel in clusters(latest(obs, t)):
            pr = 3.2 if big else 1.6
            for tau, al in zip(reversed(TAUS), (.30, .42, .56, .72)):
                for p in pts + tau * vel:
                    u, v = view.px(p)
                    d.ellipse((u - pr, v - pr, u + pr, v + pr), fill=rgba(ORANGE, al))
            for p in pts:
                u, v = view.px(p)
                d.ellipse((u - pr - .6, v - pr - .6, u + pr + .6, v + pr + .6), fill=rgba(ORANGE, 1))
            c0 = pts.mean(0); c1 = c0 + T_LOOK * vel
            if np.linalg.norm(vel) * T_LOOK > 0.04:
                a0, a1 = view.px(c0), view.px(c1)
                d.line([a0, a1], fill=rgba(ORANGE, .9), width=2)
                ang = math.atan2(a1[1] - a0[1], a1[0] - a0[0])
                hl = 9 if big else 6
                d.polygon([a1, (a1[0] - hl * math.cos(ang - .45), a1[1] - hl * math.sin(ang - .45)),
                           (a1[0] - hl * math.cos(ang + .45), a1[1] - hl * math.sin(ang + .45))], fill=rgba(ORANGE, .9))
                labels.append((a1, ang, np.linalg.norm(vel)))
        # 底盤
        x, y, yaw = (np.interp(t, od[:, 0], od[:, i]) for i in (1, 2, 3))
        u, v = view.px((x, y)); rr = ROBOT_R * S
        d.ellipse((u - rr, v - rr, u + rr, v + rr), fill=rgba(BLUE_F, 1), outline=rgba(BLUE, 1), width=2)
        fx, fy = view.px((x + ROBOT_R * .9 * math.cos(yaw), y + ROBOT_R * .9 * math.sin(yaw)))
        d.line([(u, v), (fx, fy)], fill=(255, 255, 255, 255), width=3 if big else 2)
        if not big:
            gu, gv = view.px(goal)
            d.line([(gu - 7, gv - 7), (gu + 7, gv + 7)], fill=INK, width=3)
            d.line([(gu - 7, gv + 7), (gu + 7, gv - 7)], fill=INK, width=3)
            d.text((gu + 10, gv - 10), '終點', font=fR[14], fill=INK, stroke_width=3, stroke_fill=BG)
            su, sv = view.px(scene['meta']['start'])
            d.text((su + 10, sv - 10), '起點', font=fR[14], fill=INK, stroke_width=3, stroke_fill=BG)
        out = Image.alpha_composite(img, lay)
        if big:
            dd = ImageDraw.Draw(out)
            for (pu, pv), ang, spd in labels:
                if 40 < pu < img.size[0] - 40 and 16 < pv < img.size[1] - 16:
                    ox_, oy_ = 26 * math.cos(ang), 18 * math.sin(ang)
                    dd.text((pu + ox_, pv + oy_), f'+{T_LOOK:.2f} s', font=fR[14], fill=ORANGE,
                            anchor='mm', stroke_width=3, stroke_fill=BG)
        return out, (x, y)

    times = np.arange(t0, t1, a.speed / a.fps)
    if a.preview is not None:
        times = np.array([t_plan0 + a.preview])
    proc = None
    if a.preview is None:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        proc = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo',
                                 '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(a.fps), '-i', 'pipe:0',
                                 '-an', '-c:v', 'libx264', '-threads', '2', '-preset', 'medium', '-crf', '20',
                                 '-pix_fmt', 'yuv420p', '-movflags', '+faststart', a.out], stdin=subprocess.PIPE)
    min_clr = []
    for t in times:
        x, y = np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2])
        zc = np.array([x, y]) if zc is None or a.preview is not None else zc + (np.array([x, y]) - zc) * min(1.0, (a.speed / a.fps) / 0.8)
        frame = frame0.copy()
        ovimg, _ = draw_dynamic(ov, ov.window(ov_c[0], ov_c[1], ow, oh), t, False)
        # 全景上標出放大窗
        dz = ImageDraw.Draw(ovimg)
        hw, hh = zw / ZM_S / 2, zh / ZM_S / 2
        dz.rectangle([ov.px((zc[0] - hw, zc[1] + hh)), ov.px((zc[0] + hw, zc[1] - hh))], outline=BLUE, width=1)
        frame.paste(ovimg.convert('RGB'), OV_BOX[:2])
        zmimg, _ = draw_dynamic(zm, zm.window(zc[0], zc[1], zw, zh), t, True)
        frame.paste(zmimg.convert('RGB'), ZM_BOX[:2])
        d = ImageDraw.Draw(frame)
        for box in (OV_BOX, ZM_BOX):
            d.rectangle(box, outline='#C9D2D9', width=1)
        # 狀態列（放大窗正下方）
        clr = min((np.hypot(*(interp_xy(arr, t) - (x, y))) - ROBOT_R - scene['radius'].get(nm, .25))
                  for nm, arr in peds.items())
        min_clr.append(clr)
        td = latest(tracks, t)
        n_conf = int((td[:, 10] > .5).sum()) if td is not None else 0
        v = np.interp(t, od[:, 0], od[:, 4])
        tt = max(0.0, t - t_plan0)
        d.rounded_rectangle((ZM_BOX[0], 544, ZM_BOX[2], 576), 7, fill=BAR)
        sd = latest(stat, t)
        n_st = len(sd) if sd is not None else 0
        status = f'時間 {tt:5.1f} s　車速 {v:.2f} m/s　最近行人淨距 {clr:.2f} m　移動追蹤 {n_conf}　靜止點 {n_st}'
        d.text((ZM_BOX[0] + 12, 560), status, font=fR[16], fill=INK, anchor='lm')
        d.text((ZM_BOX[0] + 8, ZM_BOX[1] + 6), '跟車放大', font=fR[15], fill=BLUE, stroke_width=3, stroke_fill=BG)
        d.text((OV_BOX[0] + 8, OV_BOX[1] + 6), '全景', font=fR[15], fill=BLUE, stroke_width=3, stroke_fill=BG)
        if t >= t_plan0 + a.arrival:
            d.text((ZM_BOX[2] - 10, ZM_BOX[1] + 6), f'到達終點 {a.arrival:.1f} s', font=fM[19], fill=GREEN,
                   anchor='ra', stroke_width=3, stroke_fill=BG)
        if proc is None:
            frame.save(a.out)
        else:
            proc.stdin.write(frame.tobytes())
    if proc is not None:
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError('ffmpeg 編碼失敗')
        info = dict(bag=str(Path(a.bag).resolve().relative_to(ROOT)), scenario=str(Path(a.scenario).resolve().relative_to(ROOT)),
                    arrival_s=round(a.arrival, 2), window_s=[round(t0 - t_plan0, 2), round(t1 - t_plan0, 2)],
                    speed=a.speed, fps=a.fps, n_frames=len(times), min_ped_clearance_m=round(float(np.min(min_clr)), 3),
                    taus_s=list(TAUS), horizon=dict(N=N, dt=DT),
                    note='錄檔重繪；預測點＝/gmpc/obstacles 表面點 o+τv；紫點＝/gmpc/static_obstacles（v=0）；綠虛線圈＝0.95 s 後真值（事後對照）；機器人 MPC 預測軌跡未記錄、未畫',
                    hashes={str(Path(p).resolve().relative_to(ROOT)): digest(p) for p in
                            [*Path(a.bag).glob('*.mcap'), a.scenario, __file__]})
        Path(a.out).with_suffix('.json').write_text(json.dumps(info, ensure_ascii=False, indent=2))
        print(json.dumps({k: info[k] for k in ('arrival_s', 'n_frames', 'min_ped_clearance_m')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
