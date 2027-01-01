#!/usr/bin/env python3
"""避障對照台（12/25，Howard「作幾個避障看哪個最好、跟之前的比較、最適配整體架構」）：鎖步模擬。
跑的是真正的節點原始碼（追蹤器 scan_obstacle_tracker、導航 GMPC＋CBF gmpc_task_node、Shield、輪速守衛），參數照 omni_bot_dynamic.launch.py（住宅任務版）；
模擬的只有：光達（360 束、10 Hz、雜訊 1 cm）、定位誤差（相關雜訊）、底盤（一階延遲＋一拍傳輸延遲）、Smac 2D 的替代品（同代價公式的 A*＋同一種平滑、1 Hz、代價圖含行人，同實跑）。
會車層是唯一換掉的東西（接口同實跑：求解前改參考視窗）。

情境族：
  n1    N1／N2 的 60 條路線（三種布局、10 位行人、7 個未知障礙；有 gz 實跑結果可以核對）
  house 住宅任務三段路（門→茶几、茶几→抽屜、抽屜→門），4 位行人、未知箱，行人時間偏移隨機
  basic 空曠處的典型會車：headon 正面、cross 橫越、oblique 斜穿、same 同向慢行、two 兩位、hall 2.2 m 走道對向、crowd 四位
用法：lockstep.py --fam house,basic --seeds 1-8 --methods none,old,topo --jobs 8 --out DIR"""
import argparse
import csv
import ctypes
import json
import math
import os
import sys
import time
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EVAL = os.path.dirname(HERE)
WS = os.path.dirname(EVAL)
for k, v in dict(HEADING='1', GMPC_TASK='1', NAV_YIELD='1', D2_YIELD_SIDE='1', YS_PRED='1', M8_SCENE_REG='20261121_m8_house_r2w3_scene.json', YS_EVAL_DIR=EVAL).items():
    os.environ.setdefault(k, v)
sys.path.insert(0, HERE)
sys.path.insert(0, EVAL)
sys.path.insert(0, os.path.join(WS, 'src', 'ammr_wholebody_mpc'))
import warnings
warnings.filterwarnings('ignore', category=RuntimeWarning)
import fake_ros                                                       # noqa: E402  （要在節點模組之前）
from fake_ros import Bus                                              # noqa: E402
import yaml                                                           # noqa: E402
from PIL import Image                                                 # noqa: E402
from scipy.ndimage import distance_transform_edt                      # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist                      # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path                          # noqa: E402
from std_msgs.msg import Float32MultiArray                            # noqa: E402
from sensor_msgs.msg import LaserScan                                 # noqa: E402
from ammr_wholebody_mpc.gmpc_task_node import GMPCTaskNode            # noqa: E402
from ammr_wholebody_mpc.scan_obstacle_tracker import ScanObstacleTracker   # noqa: E402
from ammr_wholebody_mpc.scan_safety_shield import ScanSafetyShield    # noqa: E402
from ammr_wholebody_mpc.wheel_limit_guard import WheelLimitGuard      # noqa: E402
import yield_side as YS                                               # noqa: E402
import yield_topo                                                     # noqa: E402,F401  （開工作程序之前就載入：整批用同一版程式）
import ammr_wholebody_mpc.gmpc_wb as _WB                              # noqa: E402

# CBF 單獨關閉（12/25）：節點的 cbf_enable=False 會讓障礙清單變 None、會車層跟著失效（N2 的 C 組就是這樣，紀錄裡會車層 0 次動作）
# ⇒ 這裡改成節點照常提供障礙物給會車層，只在求解器入口拿掉障礙約束。
CBF_OFF = [False]


def _cbf_keep(obs):
    """求解器看得到的障礙：全部／不給（整個 CBF 關）／只給動態（dyn）／只給靜物（sta）。會車層照樣看得到全部。"""
    m = CBF_OFF[0]
    if not m or obs is None:
        return obs
    return None if m == 'none' else [o for o in obs if bool(o.get('static')) == (m == 'sta')]


_solve0 = _WB.GMPC.solve
_WB.GMPC.solve = lambda self, *a, obstacles=None, **k: _solve0(self, *a, obstacles=_cbf_keep(obstacles), **k)

_SO = os.path.expanduser('~/.cache/avoid_bench/fastsim.so')
if not os.path.exists(_SO):                                           # 沒有才編譯（改過 fastsim.c 要先刪掉 .so）
    import subprocess
    os.makedirs(os.path.dirname(_SO), exist_ok=True)
    subprocess.run(['gcc', '-O3', '-march=native', '-shared', '-fPIC', '-o', _SO + '.%d' % os.getpid(), os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fastsim.c'), '-lm'], check=True)
    os.replace(_SO + '.%d' % os.getpid(), _SO)
LIB = ctypes.CDLL(_SO)
_d = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))      # noqa: E731
_u = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte))       # noqa: E731
_D, _I = ctypes.c_double, ctypes.c_int
DT, R_ROB, NB = 0.05, 0.30, 360
AMIN, AINC, RMAX = -3.14159, 2 * 3.14159 / 359, 10.0
_brg = np.degrees(AMIN + AINC * np.arange(NB)) % 360.0                # 車體柱子擋住的四個方向（scan_relay 同一式子：45／135／225／315° 各 ±10°，80 條光束＝無回波）
BLIND = np.any([np.minimum((_brg - c) % 360.0, 360.0 - (_brg - c) % 360.0) <= 10.0 for c in (45.0, 135.0, 225.0, 315.0)], axis=0) if os.environ.get('BENCH_BLIND', '1') == '1' else np.zeros(NB, bool)
MAPS = os.path.join(WS, 'src', 'ammr_bringup', 'maps')


# ---------------------------------------------------------------- 世界
class Grid:
    def __init__(self, occ, res, ox, oy):
        self.occ, self.res, self.ox, self.oy = np.ascontiguousarray(occ.astype(np.uint8)), res, ox, oy
        self.H, self.W = occ.shape
        self.dist = np.ascontiguousarray((distance_transform_edt(~occ.astype(bool)) * res).astype(np.float32))

    def d(self, x, y):
        c, r = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        return float(self.dist[r, c]) if 0 <= r < self.H and 0 <= c < self.W else 9.9


_G = {}


def load_map(name):
    if name not in _G:
        y = yaml.safe_load(open(f'{MAPS}/{name}.yaml'))
        im = np.array(Image.open(f"{MAPS}/{y['image']}").convert('L')).astype(float)
        _G[name] = Grid(np.flipud((255 - im) / 255.0 > 0.65), float(y['resolution']), float(y['origin'][0]), float(y['origin'][1]))
    return _G[name]


def sdf_geom(lay):
    import re
    s = open(os.path.join(WS, 'src', 'ammr_bringup', 'worlds', lay + '.sdf')).read()
    out = {}
    for m in re.finditer(r'<model name="((?:dyn|unknown)_obs_\d+)">(.*?)</model>', s, re.DOTALL):
        bx = re.search(r'<box><size>([\d.]+) ([\d.]+)', m.group(2))
        cy = re.search(r'<cylinder><radius>([\d.]+)', m.group(2))
        out[m.group(1)] = ('box', float(bx.group(1)) / 2, float(bx.group(2)) / 2) if bx else ('cyl', float(cy.group(1)), 0.0)
    return out


def shuttle(p0, p1, sp, s0, dwell=0.0, t0=0.0):
    """兩端來回；dwell：端點停留（s）。s0：起始弧長（三角波）。"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0))
    u = (p1 - p0) / max(L, 1e-9)

    def f(t):
        if L < 1e-6 or sp <= 0:
            return p0, np.zeros(2)
        if dwell <= 0:
            s = (s0 + sp * t) % (2 * L)
            return (p0 + u * s, u * sp) if s <= L else (p0 + u * (2 * L - s), -u * sp)
        T, tt = L / sp, (t + t0) % (2 * (L / sp + dwell))
        if tt < T:
            return p0 + u * sp * tt, u * sp
        if tt < T + dwell:
            return p1, np.zeros(2)
        tt -= T + dwell
        return (p1 - u * sp * tt, -u * sp) if tt < T else (p0, np.zeros(2))
    return f


def room(w, h, walls=()):
    """空房間（0..w × 0..h，0.05 m 格），四周有牆；walls：[(x0,y0,x1,y1)] 實心塊。"""
    res = 0.05
    H, W = int(round(h / res)), int(round(w / res))
    o = np.zeros((H, W), bool)
    o[:3], o[-3:], o[:, :3], o[:, -3:] = True, True, True, True
    for x0, y0, x1, y1 in walls:
        o[int(y0 / res):int(y1 / res), int(x0 / res):int(x1 / res)] = True
    return Grid(o, res, 0.0, 0.0)


def scenario(fam, name, sd):
    """回 dict(grid, map（會車層讀的地圖名或 None）, start, th, goal, mov=[(kind,a,b,fn)], unk=[(kind,x,y,a,b,yaw)], T)"""
    r = np.random.default_rng(zlib.crc32(f'{fam}|{name}|{sd}'.encode()))
    if fam == 'n1':
        E = f"{EVAL}/experiments/{'avoid_dev' if sd > 300 else 'n1_scenarios'}/{name}_crossing_k{sd}"   # 1–20＝正式路線；101–114、301 起＝開發
        d, m = yaml.safe_load(open(E + '.yaml')), json.load(open(E + '_meta.json'))
        g = sdf_geom(name)
        mov = [(*g[o['name']], shuttle(o['start'], o['end'], o['speed'], o['phase0_m'] if o['direction'] >= 0 else 2 * math.dist(o['start'], o['end']) - o['phase0_m']))
               for o in d['dynamic_obstacles']]
        unk = [(g[o['name']][0], o['x'], o['y'], g[o['name']][1], g[o['name']][2], o.get('yaw', 0.0)) for o in d['unknown_static']]
        return dict(grid=load_map(name), map=name, start=m['start'], th=None, goal=m['goal'], mov=mov, unk=unk, T=200.0)
    if fam == 'house':
        d = json.load(open(f'{EVAL}/results/mission/mission_obstacles_m8_house_r2w3.json'))
        unk = [('box', o['x'], o['y'], o['size'][0] / 2, o['size'][1] / 2, math.radians(o['yaw_deg'])) for o in d['static_unknown']]
        s, th, g = dict(table=((-0.39, -1.0), 1.0, (1.30, 4.10)), drawer=((1.08, 4.96), 2.06, (-2.87, 9.93)), door=((-3.80, 10.20), 3.17, (-0.36, -0.60)))[name]
        G = load_map('mission_house_m8b')
        pl = Planner(G)
        pl.update((s[0], s[1], 0.0), np.full(NB, np.inf))
        P = pl.plan(s, g)
        cum = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        for _ in range(200):                                          # 行人時間：抽到「照名目 0.234 m/s 走會撞上」的才用（真的有會車）
            t0 = r.uniform(0, 120)
            mov = [('cyl', w['radius'], 0.0, shuttle(w['p0'], w['p1'], w['speed_mps'] * 0.75, 0.0, w['dwell_s'], w['phase_s'] + t0)) for w in d['walkers']]
            tt = np.arange(3.0, cum[-1] / 0.234, 0.5)
            Q = np.c_[np.interp(0.234 * tt, cum, P[:, 0]), np.interp(0.234 * tt, cum, P[:, 1])]
            if min(float(np.hypot(*(q_ - f(t_ + 1.0)[0]))) for q_, t_ in zip(Q, tt) for *_x, f in mov) < 0.65:
                break
        return dict(grid=G, map='mission_house_m8b', start=s, th=th, goal=g, mov=mov, unk=unk, T=150.0)
    if fam == 'hard':                                                 # 12/31「擁擠的家」（正式比較的場景：5 位行人、4 位每秒 0.4 m；多 6 個沒登記的方盒）：任務的五段路
        d = json.load(open(f'{EVAL}/results/mission/mission_obstacles_m8_house_hard2.json'))
        unk = [('box', o['x'], o['y'], o['size'][0] / 2, o['size'][1] / 2, math.radians(o['yaw_deg'])) for o in d['static_unknown']]
        s, th, g = dict(start=((1.5, -4.5), 1.57, (0.93, -1.47)), table=((-0.36, -0.78), 0.8, (1.24, 4.21)), drawer=((0.62, 4.73), 1.58, (-2.87, 9.93)), door=((-3.35, 10.34), -1.27, (-0.36, -0.60)), home=((0.73, -0.44), 2.28, (1.48, -4.26)))[name]
        t0 = r.uniform(0, 120)                                        # 行人時間隨機，不挑
        mov = [('cyl', w['radius'], 0.0, shuttle(w['p0'], w['p1'], w['speed_mps'] * 1.6, 0.0, w['dwell_s'], w['phase_s'] + t0)) for w in d['walkers']]
        return dict(grid=load_map('mission_house_m8b'), map='mission_house_m8b', start=s, th=th, goal=g, mov=mov, unk=unk, T=150.0)
    sp, R, V = r.uniform(0.13, 0.25), 0.25, 0.234
    G, s, g, mv, C = room(14, 8), (2.0, 4.0), (12.0, 4.0), [], np.array([2.0, 4.0])
    line = lambda p, v: (lambda t, p=np.asarray(p, float), v=np.asarray(v, float): (p + v * t, v))   # noqa: E731
    if name == 'headon':
        mv = [line(C + [r.uniform(4, 7), r.uniform(-0.3, 0.3)], [-sp, r.uniform(-0.01, 0.01)])]
    elif name in ('cross', 'oblique'):
        xc, a = r.uniform(2.5, 5.0), (r.uniform(-0.3, 0.3) if name == 'cross' else r.uniform(0.6, 1.0) * r.choice([-1, 1]))
        v = sp * np.array([math.sin(a), r.choice([-1, 1]) * math.cos(a)])
        mv = [line(C + [xc, 0.0] - v * (xc / V + r.uniform(-1.5, 1.5)), v)]
    elif name == 'same':
        mv = [line(C + [r.uniform(1.2, 2.0), r.uniform(-0.25, 0.25)], [r.uniform(0.08, 0.13), 0.0])]
    elif name == 'two':
        xc, q = r.uniform(3.0, 4.5), r.choice([-1, 1])
        mv = [line(C + [r.uniform(6, 8), r.uniform(-0.3, 0.3)], [-sp, 0.0]), line(C + [xc, -q * 0.18 * xc / V], [0.0, q * 0.18])]
    elif name == 'hall':                                              # 2.2 m 寬走道對向
        G = room(14, 8, [(4, 0, 11, 2.9), (4, 5.1, 11, 8)])
        mv = [line(C + [r.uniform(6, 8.5), r.uniform(-0.45, 0.45)], [-sp, 0.0])]
    elif name == 'crowd':
        for i in range(4):
            xc, a = r.uniform(2.0, 8.0), r.uniform(-1.2, 1.2)
            v = r.uniform(0.12, 0.25) * np.array([math.sin(a) * r.choice([-1, 1]), r.choice([-1, 1]) * math.cos(a)])
            mv.append(line(C + [xc, r.uniform(-0.3, 0.3)] - v * (xc / V + r.uniform(-4, 4)), v))
    return dict(grid=G, map=None, start=s, th=0.0, goal=g, mov=[('cyl', R, 0.0, f) for f in mv], unk=[], T=110.0)


# ---------------------------------------------------------------- 導航替身：代價圖＋A*
class Planner:
    def __init__(self, G, infl=0.70, scale=3.0, rob=0.33):   # omni_bot_dynamic.launch.py：robot_radius 0.33、INFLATION 0.70（覆蓋 nav2_localization.yaml 的 0.28）
        self.G, self.M, self.infl, self.scale, self.rob = G, np.zeros_like(G.occ), infl, scale, rob
        self.buf = np.zeros(200000, np.int32)

    def update(self, pose, rg):
        G = self.G
        LIB.mark(_u(self.M), G.H, G.W, _D(G.res), _D(G.ox), _D(G.oy), _D(pose[0]), _D(pose[1]), _D(pose[2]), NB, _D(AMIN), _D(AINC), _d(rg), _D(3.0), _D(2.5))
        r0, c0, n = int((pose[1] - G.oy) / G.res), int((pose[0] - G.ox) / G.res), int(math.ceil(0.34 / G.res))   # Nav2 的 footprint_clearing：車體範圍內的標記清掉
        rr, cc = np.ogrid[max(r0 - n, 0):r0 + n + 1, max(c0 - n, 0):c0 + n + 1]
        self.M[max(r0 - n, 0):r0 + n + 1, max(c0 - n, 0):c0 + n + 1][((rr[:G.H - max(r0 - n, 0)] - r0) ** 2 + (cc[:, :G.W - max(c0 - n, 0)] - c0) ** 2) * G.res ** 2 <= 0.34 ** 2] = 0
        d = distance_transform_edt(~((G.occ | self.M).astype(bool))) * G.res
        c = np.where(d <= self.rob, 253.0, np.where(d <= self.infl, 252.0 * np.exp(-self.scale * (d - self.rob)), 0.0))
        self.cost = np.ascontiguousarray(np.where(d < 1e-6, 254, c).astype(np.uint8))

    def plan(self, p, g):
        G = self.G
        ij = lambda q: (int(math.floor((q[1] - G.oy) / G.res)), int(math.floor((q[0] - G.ox) / G.res)))   # noqa: E731
        (sr, sc), (gr, gc) = ij(p), ij(g)
        n = LIB.astar(_u(self.cost), G.H, G.W, sr, sc, gr, gc, _D(2.0), self.buf.ctypes.data_as(ctypes.POINTER(_I)), len(self.buf))
        if n < 2:
            return None
        c = self.buf[:n]
        P = np.ascontiguousarray(np.c_[G.ox + (c % G.W + 0.5) * G.res, G.oy + (c // G.W + 0.5) * G.res])
        P[-1] = g
        LIB.smooth(_d(P), n, _u(self.cost), G.H, G.W, _D(G.res), _D(G.ox), _D(G.oy), _D(0.3), _D(0.2), 1000)
        return P


def path_msg(P, t):
    m = Path()
    m.header.frame_id = 'map'
    m.header.stamp = fake_ros._Clock().now().to_msg()
    for x, y in P:
        q = PoseStamped()
        q.pose.position.x, q.pose.position.y, q.pose.orientation.w = float(x), float(y), 1.0
        m.poses.append(q)
    return m


# ---------------------------------------------------------------- 方法
def make_layer(kind, grid, use_map):
    """會車層物件；kind：none／old／old_kf／yield_topo 的各規劃器（可加 :np＝不給真實路徑，用視窗直線外推）。"""
    if kind == 'none':
        return None
    YS._MAP = dict(dist=np.flipud(grid.dist), res=grid.res, ox=grid.ox, oy=grid.oy, H=grid.H, W=grid.W)
    YS.PRED_BUDGET_MS = 0.0                                           # 決定性：不受電腦忙碌影響（計算量另外量）
    if kind == 'old':
        return YS.YieldSide()
    import yield_topo as YT
    if not hasattr(YT, '_DEF'):
        YT._DEF = dict({k: getattr(YT, k) for k in ('T_H', 'L_MAX', 'SIG0', 'SIGV', 'W_L', 'W_DL', 'W_HARD', 'W_CONS', 'KEEP', 'KEEP0', 'PLAN_DT', 'TAU_V', 'CLEAR_S', 'KF_Q', 'KF_R',
                                                   'KF_TURN', 'NET_V', 'NET_CONS', 'SEE_R', 'MPPI_K', 'MPPI_LAM', 'TRIG', 'BACK', 'OVER')}, PAD=YT.NEED0 - YS.R_BASE)
    kind = kind.replace(':np', '')
    YT.configure(**YT._DEF)                                           # 方法名可帶參數：topo@PAD=0.15,W_HARD=4（調參用）
    if '@' in kind:
        YT.configure(**{k: float(v) for k, v in (x.split('=') for x in kind.split('@')[1].split(','))})
    return YT.make(kind.split('@')[0])


class _ZeroV:
    """-zv：行人照樣認得、位置照樣更新，只是速度一律當 0（不預測）。"""
    def __init__(self, p):
        self._p = p

    def __getattr__(self, n):
        return getattr(self._p, n)

    @property
    def G(self):
        import copy
        out = []
        for k in self._p.G:
            c = copy.copy(k)
            c.x = np.array([k.x[0], k.x[1], 0.0, 0.0])
            out.append(c)
        return out


def flip_first(L, sgn=-1):
    """-flip（12/25 Howard「換邊怎麼知道換對邊」）：第一次決定從哪一邊過時，改走另一邊並維持到這次會車結束；其餘照原本。
    和不加 -flip 的同一條路線比（決定之前逐拍相同）⇒ 選的那邊有沒有比較好。另一邊走不通（代價 ≥500）⇒ 不換，記 ok=False。
    -keep（sgn=1）：照原本選的那邊，但同樣鎖住 ⇒ 和 -flip 只差「哪一邊」，比較才公平。"""
    import yield_topo as YT
    st = dict(id=None, s=0, t=None, ok=None)

    class Flip(YT.Topo):
        def plan(self, ctx):
            r = super().plan(ctx)
            if st['id'] is None:
                if not self.sig:
                    return r
                k0 = min((k for k in ctx.G if k.id in self.sig), key=lambda k: float(np.linalg.norm(k.x[:2] - ctx.q)), default=None)
                if k0 is None:
                    return r
                st.update(id=k0.id, s=sgn * self.sig[k0.id], t=round(float(ctx.t), 2))
            if not any(k.id == st['id'] for k in ctx.G) or st['ok'] is False:
                return r
            nom = ctx.P[np.minimum(ctx.i0 + 2 * np.arange(YT.M + 1), len(ctx.P) - 1)]
            cf = sorted((k for k in ctx.G if k.id in self.sig or float(np.linalg.norm(nom - (k.x[:2] + np.outer(YT.TG, k.x[2:])), axis=1).min()) < YT.NEED0 + k.r + 0.35),
                        key=lambda k: (k.id != st['id'], float(np.linalg.norm(k.x[:2] - ctx.q))))[:2]
            if cf[0].id != st['id']:
                return r
            sigs, E = [{}], [ctx.E]
            for k in cf:
                r0 = ctx.q - k.x[:2]; u0 = r0 / max(float(np.linalg.norm(r0)), 1e-6); n0 = np.array([-u0[1], u0[0]])
                R_ = ctx.W[None] - (k.x[:2] + np.outer(YT.TG, k.x[2:]))[:, None, None, :]
                band, side = np.abs(R_ @ u0) < 0.14, R_ @ n0
                blk = [np.where(band & (side * z > 0), 1e3, 0.0) for z in (1, -1)]
                sigs = [{**g, k.id: -z} for g in sigs for z in (1, -1)]
                E = [e + b for e in E for b in blk]
            Z = [(J, g, S_, L_) for g, (J, S_, L_) in zip(sigs, YT._dp(ctx, np.array(E) + YT._dev(ctx))) if g[st['id']] == st['s'] and J < 500]
            if st['ok'] is None:
                st['ok'] = bool(Z)
            if not Z:
                return r
            J, g, S_, L_ = min(Z, key=lambda z: z[0])
            self.sig = {**self.sig, **self._sides(ctx.W[S_, L_], cf), st['id']: st['s']}
            W = YT._world(ctx, S_, L_)
            return W, 'F' + ','.join(f'{i}{"+" if z > 0 else "-"}' for i, z in sorted(self.sig.items())), dict(J=round(J, 2), Js=[], d=YT._label(ctx, W)[0])
    L.PL = Flip
    return st


class Tap:
    """包一層：給真實路徑、量計算時間。"""
    TA = 0.5 * np.arange(17)

    def _intent(self, t, q, P0):
        """這一刻打算怎麼走（往前 8 s、每 0.5 s 一點）；沒有介入 ⇒ None。兩種會車層都換成同一種表示，換邊才數得公平。"""
        L = self.L
        if isinstance(L, YS.YieldSide):
            c = getattr(L, 'pchoice', None)
            if c is None:
                return None
            v = float(np.linalg.norm(np.diff(P0, axis=0), axis=1).sum()) / max((len(P0) - 1) * self.ref_dt, 1e-3)
            e = (P0[-1] - P0[0]) / max(float(np.linalg.norm(P0[-1] - P0[0])), 1e-6)
            P = np.asarray(q[:2], float) + np.outer(self.TA, e) * v * c['rho']; off = float(L.p_off)
            if c['sg'] == 2.0:
                P = P - np.outer(np.minimum(np.maximum(0.0, P @ c['u'] - c['st']), off + YS.RATE * self.TA), c['u'])
            elif c['sg'] != 0.0:
                P = P + np.outer(c['sg'] * np.minimum(np.maximum(0.0, c['sg'] * (c['st'] - P @ c['n'])), off + YS.RATE * self.TA), c['n'])
            return P
        if not getattr(L, 'active', False) or L.plan is None:
            return None
        x = t - L.plan['t0'] + self.TA
        import yield_topo as YT
        return np.c_[np.interp(x, YT.TG, L.plan['W'][:, 0]), np.interp(x, YT.TG, L.plan['W'][:, 1])]

    def _count(self, t, W):
        """對每位真實行人：打算從哪一側過（走法相對於他轉過 60° 以上才算）；新的一側連續 0.5 s 才算換。"""
        for j, (_, a, b, f) in enumerate(self.mov):
            p, v = f(Bus.t)
            z = self.sd.setdefault(j, dict(s=0, c=0, t=t, seen=-9.0))
            if W is None or float(np.linalg.norm(p - W[0])) > 4.0:
                s = 0
            else:
                r = W - (p + np.outer(self.TA, v)); an = np.unwrap(np.arctan2(r[:, 1], r[:, 0])); s = 0 if abs(an[-1] - an[0]) < math.radians(60) else (1 if an[-1] > an[0] else -1)
            if s == 0:
                if t - z['seen'] > 3.0:
                    z['s'] = 0                                        # 3 s 沒有再打算經過他 ⇒ 這次會車結束
                continue
            z['seen'] = t
            if s != z['c']:
                z['c'], z['t'] = s, t
            if t - z['t'] >= 0.5 and s != z['s']:
                if z['s'] != 0:
                    self.flips += 1
                z['s'] = s
    def __init__(self, L, node, nopath):
        self.L, self.node, self.nopath, self.ms, self.act = L, node, nopath, [], 0
        self.ref_dt = 0.05
        self.truth = None                                             # -orc：理想的動靜判斷（只留真的行人；看上限用）
        self.ev, self.evms = None, []                                 # -ev：move_evidence（雷射看過是空的）
        self.sp = False                                               # -sp：scan_peds（看雷射輪廓邊緣的行人估計）
        self.mov, self.sd, self.flips, self.fst = [], {}, 0, None     # 換邊計數（同一種算法）；-flip 的狀態

    @property
    def log(self):
        return self.L.log

    def apply(self, t, q, v, X, obs, dt):
        self.L.ref_dt = self.ref_dt
        kw = {}
        if not isinstance(self.L, YS.YieldSide):
            P = self.node.latest_path
            kw['path'] = None if (P is None or self.nopath) else np.array([[p.pose.position.x, p.pose.position.y] for p in P.poses])
        if self.truth is not None and obs is not None:
            C = [(f(Bus.t)[0], max(a, b)) for _, a, b, f in self.truth]
            obs = [o if o.get('static') or any(float(np.hypot(o['x'] - c[0], o['y'] - c[1])) < r + 0.25 for c, r in C) else {**o, 'static': True, 'vx': 0.0, 'vy': 0.0} for o in obs]
        w = time.perf_counter()
        if self.ev is not None:
            obs = self.ev.tag(Bus.t, obs)
        if self.sp:
            obs = self.L.peds.static(obs)
        P0 = np.array([[float(x[0, 2]), float(x[1, 2])] for x in X])
        i = self.L.apply(t, q, v, X, obs, dt, **kw)
        self.ms.append(1e3 * (time.perf_counter() - w))
        self._count(t, self._intent(t, q, P0))
        self.act += i is not None
        return i


NAVP = dict(horizon=20, cbf_enable=True, cbf_safe_margin=0.38, cbf_alpha=3.0, cbf_slack_weight=5.0e2, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.20,
            cbf_slack_max_scale=20.0, static_cbf_safe_margin=0.38, cbf_static_slack_scale=1.0, ax_max=6.25, ay_max=6.25, az_max=25.51, detour_max_offset=0.35,
            heading_enable=True, heading_weight=2.0, heading_lookahead_m=1.2, heading_rate_max=1.0, cmd_vel_topic='/cmd_vel_nav')


TPMS = []


def run(fam, name, sd, kind, cbf=None, vmax=0.26, trace=False, shield=True, rob=0.33, sm=0.38, us=False, drop=0.0, loc=0.0, sha=0.0, sh0=-1.0, orc=False, ev=False, sp=False, pm=False, cbm=0.38, pk=None, vy0=False, pp=0, flip=0, zv=False, psm=0.0, pst=False, pw=False, nv=False, nd=False, inf=0.70, psa=False, psad=0.80, nwk=False, tp=None, gb=False, hr=0.0, wz=0.0, tru=False, fir=0, cup=False, amx=0.0):
    S = scenario(fam, name, sd)
    if nwk:                                                           # -nwk：把行人拿掉（放到 1 km 外不動）＝再好的規劃器最多能多省多少時間的上限（Howard 12/25「有更好的嗎」）
        S['mov'] = [(k_, a_, b_, lambda t_: (np.array([1e3, 1e3]), np.zeros(2))) for k_, a_, b_, _ in S['mov']]
    G, rng = S['grid'], np.random.default_rng(zlib.crc32(f'noise|{fam}|{name}|{sd}'.encode()))
    Bus.reset()
    gp = yaml.safe_load(open(f'{WS}/src/ammr_wholebody_mpc/config/gmpc_params.yaml'))['gmpc_controller']['ros__parameters']
    Bus.params = dict(gmpc_node={}, scan_obstacle_tracker=dict(publish_markers=False),
                      scan_safety_shield=dict(wheel_rows=True, wheel_dt=0.045, final_cmd_topic='/cmd_vel', cmd_out_topic='/cmd_vel_smoothed', **({'alpha': sha} if sha else {}), **({'d0': sh0} if sh0 >= 0 else {})),
                      wheel_limit_guard=dict(v_xy_max=vmax, assume_stopped_at_start=True))
    CBF_OFF[0] = cbf or None
    nav = {**gp, **NAVP, 'static_cbf_safe_margin': sm, 'cbf_safe_margin': cbm, **({'vx_max': vmax, 'vy_max': vmax, 'v_nominal': min(0.26, vmax)} if vmax else {})}
    import yield_topo as YT_
    YT_.FUT = None
    if tru:                                                           # -tru：選邊層知道行人真正的未來位置（含什麼時候折返）——量「預測完美」的上限
        def fut(k_):
            c_ = min((f_ for *_, f_ in S['mov']), key=lambda f_: float(np.hypot(*(f_(Bus.t)[0] - k_.x[:2]))))
            P_ = np.array([c_(Bus.t + x)[0] for x in YT_.TG])
            return P_ + (k_.x[:2] - P_[0]) if float(np.hypot(*(P_[0] - k_.x[:2]))) < 0.7 else k_.x[:2] + np.outer(YT_.TG, k_.x[2:])
        YT_.FUT = fut
    if hr:                                                            # -hr30：車頭參考每秒最多轉 0.30 rad（完整任務的 REF_WCAP）；-wz50：轉速上限 0.50（完整任務的偏航框）。12/31：不設的話路徑換邊時車會用 1.13 rad/s 原地打轉、輪速全被轉彎用掉，完整任務不會這樣
        nav['heading_rate_max'] = hr
    if wz:
        nav['wz_max'] = wz
    if vy0:                                                           # -vy0：鎖住側移（vy≡0，只能前進＋轉向；車頭照路徑方向）——側移必要性的對照
        nav['vy_max'] = 1e-3
    Bus.params['gmpc_node'] = Bus.params['gmpc_controller'] = nav
    th0 = S['th'] if S['th'] is not None else 0.0
    q = np.array([S['start'][0], S['start'][1], th0], float)
    bias = np.array([rng.normal(0, 0.03), rng.normal(0, 0.03), rng.normal(0, 0.006)])
    est = [tuple(q + bias)]
    Bus.pose_fn = staticmethod(lambda: est[0])
    os.environ['NAV_UNSTUCK'] = '1' if us else '0'                    # 節點既有的「卡住解鎖」（11/27 開發，預設關）
    os.environ['NAV_ZERO_OBS_VEL'] = '1' if zv else '0'               # -zv：不用行人速度（CBF、會車層、全域規劃都當他停在現在的位置；每拍更新）＝有無預測的對照
    os.environ['PATH_SMOOTH'], os.environ['PATH_SMOOTH_START'] = str(psm), '1' if pst else '0'   # -psm40：全域路徑先磨平（σ 0.40 m）；-pst：從車子現在的位置開始
    os.environ['PATH_SMOOTH_AHEAD'], os.environ['PATH_SMOOTH_AHEAD_D'] = '1' if psa else '0', str(psad)   # -psa：磨平時連行人等一下會在的位置也不准更靠近（-psa50＝離人 0.50 m 以內才管；預設 0.80）
    os.environ['PATH_WIDE'] = '1' if pw else '0'                      # -pw：磨平後再往空的地方靠（path_smooth.widen_path）
    YS._MAP = dict(dist=np.flipud(G.dist), res=G.res, ox=G.ox, oy=G.oy, H=G.H, W=G.W)
    trk, shd, grd = ScanObstacleTracker(), ScanSafetyShield(), WheelLimitGuard()
    ctl = GMPCTaskNode()
    Bus.timers = []
    og = OccupancyGrid()
    og.info.width, og.info.height, og.info.resolution = G.W, G.H, G.res
    og.info.origin.position.x, og.info.origin.position.y = G.ox, G.oy
    og.data = (G.occ.astype(np.int8) * 100).ravel().tolist()
    trk._map_cb(og)
    rf = np.random.default_rng(zlib.crc32(f'fault|{fam}|{name}|{sd}'.encode()))
    if drop:                                                          # 感知失效：每隔 6–12 s，導航節點有 drop 秒收到空的障礙清單（追蹤器看漏時就是這個樣子）；Shield 直接看光達、不受影響
        W_, tb = [], 4.0
        while tb < S['T']:
            tb += rf.uniform(6.0, 12.0)
            W_.append((tb, tb + drop))
            tb += drop
        blind = lambda: any(a_ <= Bus.t < b_ for a_, b_ in W_)        # noqa: E731
        for tp in ('/gmpc/obstacles', '/gmpc/static_obstacles'):
            assert Bus.subs.get(tp), tp
            Bus.subs[tp] = [lambda m, cb=cb: cb(Float32MultiArray(data=[]) if blind() else m) for cb in Bus.subs[tp]]
    off = loc * np.array([math.cos(ph := rf.uniform(-math.pi, math.pi)), math.sin(ph), 0.0])   # 定位偏移：t＝10–12 s 之間偏出去、之後固定
    L = make_layer(kind, G, S['map'] is not None)
    tap = Tap(L, ctl, kind.endswith(':np')) if L is not None else None
    ctl._t_ys = tap
    ctl._t_hits = (lambda: getattr(L.peds, 'hits', None) if L is not None and hasattr(L, 'peds') else getattr(spx, 'hits', None) if spx is not None else None)
    ctl._t_walk = (lambda: L.peds.G if L is not None and getattr(L, 'peds', None) is not None else spx.G if spx is not None else None)
    if tap is not None:
        tap.mov = S['mov']
        if flip:
            tap.fst = flip_first(L, flip)
    if orc and tap is not None:
        tap.truth = S['mov']
    if sp and tap is not None:
        import scan_peds as SP
        SP.ZV = bool(zv)                                              # 模組只在載入時讀一次環境變數；同一個工作程序會跑很多條，每條都要重設
        L.peds, tap.sp = SP.ScanPeds(), True
        if isinstance(L, YS.YieldSide):                               # old_kf 逐條用 trk（scan_peds 的 trk 含靜物）⇒ 只給在走的人
            class _V:
                sp_ = L.peds
                trk = property(lambda self: self.sp_.G)
                G = property(lambda self: self.sp_.G)
                hits = property(lambda self: getattr(self.sp_, 'hits', None))   # 路徑磨平的「不准更靠近掃描點」要用
                scan, step, static = (lambda self, *a: self.sp_.scan(*a)), (lambda self, *a: self.sp_.step(*a)), (lambda self, o: self.sp_.static(o))
            L.peds = _V()
        if zv:
            L.peds = _ZeroV(L.peds)
    spx = None
    if pp and L is None:                                              # 沒有會車層、只讓全域規劃用預測位置（none-pp）：自己跑一份行人估計
        import scan_peds as SP
        SP.ZV = bool(zv)                                              # 模組只在載入時讀一次環境變數；同一個工作程序會跑很多條，每條都要重設
        spx = SP.ScanPeds()
    if ev and tap is not None:
        import move_evidence as ME
        tap.ev = ME.Evidence()
    cmd = dict(nav=np.zeros(3), out=np.zeros(3), sm=np.zeros(3), t=-9.0, solve=[], sh=0, shn=0)
    tw = lambda m: np.array([m.linear.x, m.linear.y, m.angular.z])    # noqa: E731
    Bus.taps['/cmd_vel_nav'] = lambda m: cmd.update(nav=tw(m), t=Bus.t)
    Bus.taps['/cmd_vel'] = lambda m: cmd.update(out=tw(m))
    Bus.taps['/gmpc/solve_time_ms'] = lambda m: cmd['solve'].append(m.data)
    Bus.taps['/shield/diag'] = lambda m: cmd.update(sh=cmd['sh'] + (m.data[1] > 0.5), shn=cmd['shn'] + 1)
    PL = Planner(G, infl=inf, rob=rob)
    PK = None
    if pk:                                                            # -pkXYY：全域路徑換邊的耐心（X＝一樣長、YY＝變長時要連續提出幾秒才換；path_keep.py）
        import path_keep as PKM                                     # （同資料夾；試過沒有好處，節點沒有接）
        PKM.T_SAME, PKM.T_LONG = pk
        PK = PKM.PathKeep()
    unk_b = np.array([[u[1], u[2], u[3], u[4], u[5]] for u in S['unk'] if u[0] == 'box']).reshape(-1, 5)
    unk_c = np.array([[u[1], u[2], u[3]] for u in S['unk'] if u[0] == 'cyl']).reshape(-1, 3)
    v, u_prev, rows, rg, tpl = np.zeros(3), np.zeros(3), [], np.full(NB, np.inf), 0.0
    GB_ = None
    goal, ok, hold = np.asarray(S['goal'], float), False, 0

    def clear(p, t):
        dm = 9.9
        for k, a, b, f in S['mov']:
            c, _ = f(t)
            if k == 'cyl':
                dd = float(np.hypot(*(p - c))) - a
            else:
                e = np.abs(p - c) - (a, b)
                dd = float(np.hypot(*np.maximum(e, 0))) if (e > 0).any() else float(e.max())
            dm = min(dm, dd)
        ds = G.d(*p)
        for k, x, y, a, b, yaw in S['unk']:
            if k == 'cyl':
                ds = min(ds, math.hypot(p[0] - x, p[1] - y) - a)
            else:
                cs, sn = math.cos(-yaw), math.sin(-yaw)
                e = np.abs([cs * (p[0] - x) - sn * (p[1] - y), sn * (p[0] - x) + cs * (p[1] - y)]) - (a, b)
                ds = min(ds, float(np.hypot(*np.maximum(e, 0))) if (e > 0).any() else float(e.max()))
        return dm - R_ROB, ds - R_ROB

    if amx:                                                           # -amx15：導航最佳化的車加速度上限 1.5 m/s²（轉動照輪子半徑 0.245 m 換算）；後續研究/F_拉開差距的任務/開車更平順_0101
        ctl._cfg.a_max = np.array([amx, amx, amx / 0.245])
    if fir:
        FK_, FB_ = np.hanning(fir + 2)[1:-1], np.zeros((fir, 3))
        FK_ = FK_ / FK_.sum()
    n = int(S['T'] / DT)
    a_b, a_n = 1 - math.exp(-DT / 0.10), math.exp(-DT / 3.0)
    for i in range(n):
        Bus.t = t = i * DT + 1.0
        for _ in range(2):                                            # 底盤：命令晚一拍、速度一階延遲 0.10 s
            v += (1 - math.exp(-0.5 * DT / 0.10)) * (u_prev - v)
            c_, s_ = math.cos(q[2]), math.sin(q[2])
            q[:2] += 0.5 * DT * np.array([c_ * v[0] - s_ * v[1], s_ * v[0] + c_ * v[1]])
            q[2] += 0.5 * DT * v[2]
        u_prev = cmd['out'].copy()
        bias = a_n * bias + math.sqrt(1 - a_n ** 2) * rng.normal(0, 1, 3) * (0.03, 0.03, 0.006)
        est[0] = tuple(q + bias + off * min(max((t - 10.0) / 2.0, 0.0), 1.0))
        if i % 2 == 0:
            C, B = [tuple(x) for x in unk_c], [tuple(x) for x in unk_b]
            for k, a, b, f in S['mov']:
                p, _ = f(t)
                if k == 'cyl':
                    C.append((p[0], p[1], a))
                else:
                    B.append((p[0], p[1], a, b, 0.0))
            C, B = np.array(C, float).reshape(-1, 3), np.array(B, float).reshape(-1, 5)
            LIB.raycast(G.dist.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), G.H, G.W, _D(G.res), _D(G.ox), _D(G.oy), _D(q[0]), _D(q[1]), _D(q[2]), NB, _D(AMIN), _D(AINC),
                        _D(RMAX), _d(np.ascontiguousarray(C)), len(C), _d(np.ascontiguousarray(B)), len(B), _d(rg))
            rg += rng.normal(0, 0.01, NB)
            rg[BLIND] = np.inf
            m = LaserScan()
            m.header.frame_id, m.header.stamp = 'lidar_link', fake_ros._Clock().now().to_msg()
            m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = AMIN, -AMIN, AINC, 0.12, RMAX
            m.ranges = rg.astype(np.float32).tolist()
            if tap is not None and tap.ev is not None:
                w_ = time.perf_counter()
                tap.ev.scan(t, est[0], rg, AMIN, AINC)
                tap.evms.append(1e3 * (time.perf_counter() - w_))
            if tap is not None and tap.sp:
                w_ = time.perf_counter()
                L.peds.scan(t, est[0], rg, AMIN, AINC)
                tap.evms.append(1e3 * (time.perf_counter() - w_))
            if spx is not None:
                spx.scan(t, est[0], rg, AMIN, AINC)
                spx.step(t, np.array(est[0][:2]), [])
            trk._scan_cb(m)
            shd._scan_cb(m)
        if t >= tpl:
            tpl = t + 1.0
            rp = rg
            if pm and L is not None:                                  # -pm：會車層認得、在走的人不給全域規劃看（光束當無回波）⇒ 只有一個規劃在繞他
                rp, q_ = rg.copy(), est[0]
                br = np.arctan2(np.sin(q_[2] + AMIN + AINC * np.arange(NB)), np.cos(q_[2] + AMIN + AINC * np.arange(NB)))
                for k in L.peds.G:
                    d_ = k.x[:2] - np.array(q_[:2])
                    D_, a_ = float(np.hypot(*d_)), math.atan2(d_[1], d_[0])
                    if float(np.linalg.norm(k.x[2:])) >= 0.08 and D_ > 0.3:
                        w_ = math.asin(min(1.0, (max(k.r, 0.25) + 0.12) / D_))
                        rp[(np.abs((br - a_ + math.pi) % (2 * math.pi) - math.pi) <= w_) & (np.abs(rg - D_) <= max(k.r, 0.25) + 0.25)] = np.inf
            if pp:                                  # -pp／-pc：走動中的人移到會合時的位置／只清掉（plan_scan.py；-pm 當無回波 ⇒ 地圖留殘影，結果不可用）
                import plan_scan as PSM
                rp = PSM.plan_scan(est[0], rg, AMIN, AINC, (L.peds if spx is None else spx).G, predict=pp != 1 and not tp, **({k_: v_ for k_, v_ in pp.items() if k_ != 'tag'} if isinstance(pp, dict) else {}))
                rp[BLIND] = np.inf
            if gb:                                                    # -gb：停在縫口太久 ⇒ 在前方路上畫一道只給規劃器看的牆，讓它改走別邊（gap_block.py）
                import gap_block as GBM
                if i == 0 or GB_ is None:
                    GB_, gb_p, gb_t = GBM.GapBlock(), None, 0.0
                pw_ = [k_.x[:2] for k_ in (L.peds if spx is None else spx).G if float(np.hypot(*k_.x[2:4])) >= 0.08]
                GB_.update(t, est[0], goal, gb_p, gb_t, GBM.static_pts(est[0], rg, AMIN, AINC, pw_, blind=BLIND), pw_)
                rp = GB_.apply(est[0], rp, AMIN, AINC, BLIND)
            PL.update(est[0], rp)
            if tp:
                import plan_time as PTM                           # 同一個資料夾
                w_ = time.perf_counter()
                R_ = PTM.plan(PL.cost, G.res, G.ox, G.oy, est[0], goal, [(k_.x[0], k_.x[1], k_.x[2], k_.x[3], max(float(k_.r), 0.25)) for k_ in (L.peds if spx is None else spx).G if float(np.hypot(*k_.x[2:4])) >= 0.08], **{a_: b_ for a_, b_ in tp.items() if a_ != 'tag'})
                TPMS.append(1e3 * (time.perf_counter() - w_))
                P = None if R_ is None else R_[0]
                if P is not None and len(P) >= 2:
                    P[-1] = goal
                    LIB.smooth(_d(P), len(P), _u(PL.cost), G.H, G.W, _D(G.res), _D(G.ox), _D(G.oy), _D(0.3), _D(0.2), 1000)
                else:
                    P = PL.plan(est[0], goal)
            else:
                P = PL.plan(est[0], goal)
            if gb and P is not None and len(P) >= 2:
                gb_p, gb_t = np.array(P)[:, :2], t
            if P is not None and (PK is None or PK.take(t, est[0], P)):
                ctl._plan_cb(path_msg(P, t))
        nav0 = cmd['nav'].copy() if t - cmd['t'] <= 1.0 else np.zeros(3)   # nav2 速度平滑器（20 Hz、開迴路）用的是上一筆 GMPC 命令
        lim = np.array([6.25, 6.25, 25.51]) * DT
        cmd['sm'] = np.clip(cmd['sm'] + np.clip(nav0 - cmd['sm'], -lim, lim), [-0.2775, -0.2775, -1.1327], [0.2775, 0.2775, 1.1327])
        if fir:                                                       # -fir10：給車的命令再磨平（Hann 窗 10 拍＝0.5 s，只用過去 ⇒ 晚 0.25 s）；端水離線用（後續研究/F_拉開差距的任務/端水_0101）
            FB_[:-1], FB_[-1] = FB_[1:].copy(), cmd['sm']
        if nv or nd:                                                  # -nv：完整任務的規則——離牆、家具不到 30 cm 限速 0.12 m/s，到 70 cm 才回到 0.26（速度框＋參考速度，同 door_pass_ctrl.near_v 的用法）
            import path_smooth as PWM
            vb = float(PWM.v_cap(G.d(*est[0][:2])))
            if nd and float(np.hypot(*cmd['nav'][:2])) >= 0.03:       # -nd：改成看方向（同 door_pass_ctrl._near_dir；這裡用距離場算「再往前 10 cm 會離牆多近」）
                cy, sy = math.cos(est[0][2]), math.sin(est[0][2])
                e_ = np.array([cy * cmd['nav'][0] - sy * cmd['nav'][1], sy * cmd['nav'][0] + cy * cmd['nav'][1]]) / float(np.hypot(*cmd['nav'][:2]))
                d0_ = float(G.d(*est[0][:2]))
                a_ = math.sin(min(math.asin(min(max((d0_ - float(G.d(est[0][0] + 0.10 * e_[0], est[0][1] + 0.10 * e_[1]))) / 0.10, -1.0), 1.0)) + 0.30, math.pi / 2))
                vb = 0.26 if a_ <= 1e-3 else float(np.clip((d0_ - 0.30 - 0.13) / (a_ * 0.5), 0.12, 0.26))
            if i == 0:
                nv0 = (np.asarray(ctl._cfg.u_min, float).copy(), np.asarray(ctl._cfg.u_max, float).copy(), float(ctl.v_nom))
            lim_ = np.array([vb, vb, 9.0])
            ctl._cfg.u_min, ctl._cfg.u_max, ctl.v_nom = np.maximum(nv0[0], -lim_), np.minimum(nv0[1], lim_), min(nv0[2], 0.95 * vb)
        ctl._control_step()
        w = Twist()
        w.linear.x, w.linear.y, w.angular.z = (float(z) for z in (FK_ @ FB_ if fir else cmd['sm']))
        if shield:
            shd._cmd_cb(w)
        else:
            grd._in(w)
        grd._tick()
        dm, ds = clear(q[:2], t)
        c_, s_ = math.cos(q[2]), math.sin(q[2])
        rows.append((t, *q, c_ * v[0] - s_ * v[1], s_ * v[0] + c_ * v[1], v[2], dm, ds))
        if np.hypot(*(q[:2] - goal)) < 0.36:
            hold += 1
            if hold >= 6:
                ok = True
                break
        else:
            hold = 0
    H = np.array(rows)
    o = metrics(H, ok, S, goal)
    if cup:
        import cup_slosh as CUP
        o['cup'], o['hard'] = CUP.cup(H), CUP.hard(H)
    if GB_ is not None:
        o['gb'] = GB_.log
    if tp and TPMS:
        o.update(tp50=round(float(np.median(TPMS)), 1), tpmax=round(float(np.max(TPMS)), 1))
        TPMS.clear()
    o.update(fam=fam, name=name, seed=sd, method=kind + ({'none': '-nocbf', 'dyn': '-cbfdyn', 'sta': '-cbfsta'}[cbf] if cbf else '') + ('' if shield else '-nosh') + ('-zv' if zv else '') + (f'-psm{round(100 * psm)}' if psm else '') + ('-pst' if pst else '') + ('-psa' + (f'{round(100 * psad)}' if psad != 0.80 else '') if psa else '') + ('-pw' if pw else '') + ('-nv' if nv else '') + ('-nd' if nd else '') + (f'-rob{round(100 * rob)}' if rob != 0.33 else '') + (f'-inf{round(100 * inf)}' if inf != 0.70 else '') + (f'-sm{round(100 * sm)}' if sm != 0.38 else '') + (f'-drop{round(10 * drop)}' if drop else '') + (f'-loc{round(100 * loc)}' if loc else '') + (f'-sha{round(10 * sha)}' if sha else '') + (f'-shz{round(100 * sh0)}' if sh0 >= 0 else '') + ('-us' if us else '') + ('-orc' if orc else '') + ('-ev' if ev else '') + ('-sp' if sp else '') + ('-pm' if pm else '') + (pp['tag'] if isinstance(pp, dict) else {0: '', 1: '-pc'}[pp]) + (f'-dm{round(100 * cbm)}' if cbm != 0.38 else '') + (f'-pk{pk[0]:.0f}{pk[1]:02.0f}' if pk else '') + ('-vy0' if vy0 else '') + ('-nwk' if nwk else '') + (tp['tag'] if tp else '') + ('-gb' if gb else '') + ({-1: '-flip', 1: '-keep'}.get(flip, '')), solve_ms=round(float(np.mean(cmd['solve'])), 2) if cmd['solve'] else None, shield=round(cmd['sh'] / max(cmd['shn'], 1), 3),
             sw=0, act=0.0, ms50=0.0, ms99=0.0, msmax=0.0)
    if tap is not None:
        E = [e for e in tap.log if e.get('what') in ('yield_pred', 'yield_topo')]
        o.update(sw=max(0, len(E) - 1 - sum(e.get('what', '').endswith('release') for e in tap.log[:-1])), nsel=len(E), act=round(tap.act / max(len(tap.ms), 1), 3),
                 flips=tap.flips, fst=tap.fst, first=next(({k: e.get(k) for k in ('t', 'cls', 'J', 'Js')} for e in tap.log if e.get('what') == 'yield_topo' and e.get('cls') not in (None, 'N')), None),
                 ms50=round(float(np.percentile(tap.ms, 50)), 2), ms99=round(float(np.percentile(tap.ms, 99)), 2), msmax=round(float(np.max(tap.ms)), 2))
    return (o, H, S, tap) if trace else o


def swings(x, thr):
    """來回次數：訊號反向超過 thr 才算一次（遲滯，不數小抖動）。"""
    n, d, e = 0, 0, x[0] if len(x) else 0.0
    for v in x:
        if d >= 0 and v > e or d <= 0 and v < e:
            if d == 0 and abs(v - e) < thr:
                continue
            d, e = (d or (1 if v > e else -1)), v
        elif abs(v - e) >= thr:
            d, e, n = -d, v, n + 1
    return n


def crossings(H, S):
    """12/25 車穿過每個人的行進線時，是從他面前還是背後過（Burgess-Limerick 2024 VIII-1：沒有預測會「切到人前面」）。
    左右位置要從一側 0.15 m 外走到另一側 0.15 m 外才算一次；人停下或回頭就重新計。回 [[秒, 1＝前面／0＝背後, 表面距離 m], …]，只記 2 m 內。"""
    out, t = [], H[:, 0]
    for k, a, b, f in S['mov']:
        ra = a if k == 'cyl' else math.hypot(a, b)
        PV = [f(x) for x in t]
        p, v = np.array([x[0] for x in PV]), np.array([x[1] for x in PV])
        sp = np.hypot(v[:, 0], v[:, 1])
        e = v / np.maximum(sp, 1e-9)[:, None]
        d = H[:, 1:3] - p
        ah, lt = (d * e).sum(1), e[:, 0] * d[:, 1] - e[:, 1] * d[:, 0]
        side, jz = 0, 0
        for j in range(1, len(t)):
            if sp[j] < 0.05 or float(e[j] @ e[j - 1]) < 0.5:
                side = 0
                continue
            if lt[j] * lt[j - 1] <= 0:
                jz = j                                                # 最近一次正好在他的行進線上
            if abs(lt[j]) > 0.15:
                n = 1 if lt[j] > 0 else -1
                if side == -n and abs(ah[jz]) < 2.0 + ra + R_ROB:
                    out.append([round(float(t[jz]), 1), int(ah[jz] > 0), round(float(abs(ah[jz]) - ra - R_ROB), 2)])
                side = n
    return sorted(out)


def metrics(H, ok, S, goal):
    dt, W = DT, H[:, 4:6]
    sp = np.hypot(W[:, 0], W[:, 1])
    k = np.ones(7) / 7
    Ws = np.c_[np.convolve(W[:, 0], k, 'same'), np.convolve(W[:, 1], k, 'same')]
    acc = np.diff(Ws, axis=0) / dt
    path = np.r_[0, np.cumsum(np.hypot(*np.diff(H[:, 1:3], axis=0).T))]
    # 往回走：離目標的直線距離變大的總量（扣掉 5 cm 以下的雜動）
    j = np.arange(0, len(H), 10)
    dg = np.hypot(*(H[j, 1:3] - goal).T)
    back = float(np.maximum(np.diff(dg), 0).sum())
    e = np.gradient(np.convolve(H[:, 1], np.ones(21) / 21, 'same')), np.gradient(np.convolve(H[:, 2], np.ones(21) / 21, 'same'))
    head = np.unwrap(np.arctan2(e[1], e[0]))
    mv = sp > 0.05
    turn = float(np.abs(np.diff(head[mv])).sum()) if mv.sum() > 5 else 0.0
    act = 0                                                           # 車主動撞：第一次接觸前 0.5 s 平均速度仍朝那個人 ≥0.05 m/s（否則＝車停著或在退、人走進來）
    if H[:, 7].min() < 0:
        i = int(np.argmax(H[:, 7] < 0))
        c = min((f(H[i, 0])[0] for _, _, _, f in S['mov']), key=lambda c: float(np.hypot(*(H[i, 1:3] - c))))
        act = int(float(W[max(0, i - 10):i + 1].mean(0) @ (c - H[i, 1:3])) / max(float(np.hypot(*(c - H[i, 1:3]))), 1e-6) >= 0.05)
    lat = -np.sin(np.unwrap(H[:, 3])) * Ws[:, 0] + np.cos(np.unwrap(H[:, 3])) * Ws[:, 1]
    X = crossings(H, S)
    return dict(xf=sum(1 for x in X if x[1] and x[2] < 1.0), xb=sum(1 for x in X if not x[1] and x[2] < 1.0), xev=X, hit_act=act, zig=swings(head[mv], math.radians(20)) if mv.sum() > 5 else 0, go=swings(np.convolve(sp, np.ones(11) / 11, 'same'), 0.08), vyrev=swings(lat, 0.06), ok=int(ok), T=round(float(H[-1, 0] - H[0, 0]), 2), clr_dyn=round(float(H[:, 7].min()), 3), clr_sta=round(float(H[:, 8].min()), 3),
                clean=int(ok and H[:, 7].min() >= 0 and H[:, 8].min() >= 0), hit_dyn=int(H[:, 7].min() < 0), hit_sta=int(H[:, 8].min() < 0),
                near=round(float((H[:, 7] < 0.20).sum() * dt), 2), path=round(float(path[-1]), 2), back=round(back, 2), turn=round(turn, 2), stop=round(float((sp < 0.03).sum() * dt), 2),
                acc=round(float(np.sqrt((acc ** 2).sum(1).mean())), 4), yawrms=round(float(np.sqrt(np.mean(H[:, 6] ** 2))), 4))


CASES = dict(n1=['n1_bigarena', 'n1_office', 'n1_warehouse'], house=['table', 'drawer', 'door'], hard=['start', 'table', 'drawer', 'door', 'home'], basic=['headon', 'cross', 'oblique', 'same', 'two', 'hall', 'crowd'])


def _ver():
    import hashlib
    return hashlib.sha256(b''.join(open(os.path.join(EVAL, f), 'rb').read() for f in ('yield_topo.py', 'yield_side.py', 'scan_peds.py', 'plan_scan.py', 'path_smooth.py', 'gap_block.py', 'avoid_bench/path_keep.py', 'avoid_bench/lockstep.py'))).hexdigest()[:10]


VER = _ver()


def parse(m0):
    """方法名後面可加：-nocbf／-cbfdyn／-cbfsta（CBF 全關／只留行人／只留靜物）、-nosh（Shield 關）、-rob40（規劃器車半徑 0.40）、-sm30（CBF 靜物邊界 0.30）、-us（NAV_UNSTUCK 卡住解鎖）、-drop20（障礙清單間歇消失 2.0 s）、-loc20（定位偏 0.20 m）、-sha60／-shz0（Shield 的 alpha 6.0、靜止間距 d0 0 m）、-orc（理想的動靜判斷，看上限）、-ev（move_evidence 動靜判斷）、-sp（scan_peds 行人估計）、-pm（在走的人不給全域規劃看）、-dm45（CBF 行人邊界 0.45，原 0.38）。BENCH_BLIND=0 ⇒ 不模擬雷射盲區（12/25 中午以前的結果）。"""
    import re
    k, cbf, kw = m0, None, {}
    for sfx, m in (('-nocbf', 'none'), ('-cbfdyn', 'dyn'), ('-cbfsta', 'sta')):
        if sfx in k:
            k, cbf = k.replace(sfx, ''), m
    if '-us' in k:
        k, kw['us'] = k.replace('-us', ''), True
    if '-orc' in k:
        k, kw['orc'] = k.replace('-orc', ''), True
    if '-ev' in k:
        k, kw['ev'] = k.replace('-ev', ''), True
    if '-sp' in k:
        k, kw['sp'] = k.replace('-sp', ''), True
    m_ = re.search(r'-pp(T(\d+))?(V(\d+))?(K)?(F(\d+))?|-pc', k)             # -ppT30＝最多預測 3.0 s；V25＝只處理 0.25 m/s 以下的人；K＝現在到未來整段都擋
    if m_:
        k = k.replace(m_[0], '')
        kw['pp'] = 1 if m_[0] == '-pc' else dict(tmax=int(m_[2]) / 10 if m_[2] else 5.0, vhi=int(m_[4]) / 100 if m_[4] else 9.0, cap=bool(m_[5]), front=int(m_[7]) / 10 if m_[7] else 0.0, tag=m_[0])
    if '-pm' in k:
        k, kw['pm'] = k.replace('-pm', ''), True
    m_ = re.search(r'-dm(\d+)', k)
    if m_:
        k, kw['cbm'] = k.replace(m_.group(0), ''), int(m_.group(1)) / 100.0
    m_ = re.search(r'-psm(\d+)', k)
    if m_:
        k, kw['psm'] = k.replace(m_.group(0), ''), int(m_.group(1)) / 100
    if '-pst' in k:
        k, kw['pst'] = k.replace('-pst', ''), True
    m_ = re.search(r'-psa(\d*)', k)
    if m_:
        k, kw['psa'], kw['psad'] = k.replace(m_.group(0), ''), True, int(m_.group(1)) / 100 if m_.group(1) else 0.80
    for sfx, z in (('-pw', 'pw'), ('-nv', 'nv'), ('-nd', 'nd')):
        if sfx in k:
            k, kw[z] = k.replace(sfx, ''), True
    if '-zv' in k:
        k, kw['zv'] = k.replace('-zv', ''), True
    for sfx, z in (('-flip', -1), ('-keep', 1)):
        if sfx in k:
            k, kw['flip'] = k.replace(sfx, ''), z
    m_ = re.search(r'-tp(W(\d+))?(D(\d+))?(H(\d+))?', k)                  # -tp：全域路徑改用有時間的局部規劃（W 軟代價 0.1、D 軟邊界 cm、H 硬邊界 cm）
    if m_:
        k, kw['tp'] = k.replace(m_[0], ''), dict(tag=m_[0], **({'ws': int(m_[2]) / 10} if m_[2] else {}), **({'ds': int(m_[4]) / 100} if m_[4] else {}), **({'dh': int(m_[6]) / 100} if m_[6] else {}))
    if '-gb' in k:
        k, kw['gb'] = k.replace('-gb', ''), True
    m_ = re.search(r'-fir(\d+)', k)
    if m_:
        k, kw['fir'] = k.replace(m_.group(0), ''), int(m_.group(1))
    m_ = re.search(r'-amx(\d+)', k)
    if m_:
        k, kw['amx'] = k.replace(m_.group(0), ''), int(m_.group(1)) / 10
    if '-cup' in k:
        k, kw['cup'] = k.replace('-cup', ''), True
    if '-tru' in k:
        k, kw['tru'] = k.replace('-tru', ''), True
    if '-nwk' in k:
        k, kw['nwk'] = k.replace('-nwk', ''), True
    if '-vy0' in k:
        k, kw['vy0'] = k.replace('-vy0', ''), True
    m_ = re.search(r'-pk(\d)(\d\d)', k)
    if m_:
        k, kw['pk'] = k.replace(m_.group(0), ''), (float(m_.group(1)), float(m_.group(2)))
    if '-nosh' in k:
        k, kw['shield'] = k.replace('-nosh', ''), False
    for key, sc in (('hr', 100), ('wz', 100), ('rob', 100), ('inf', 100), ('sm', 100), ('drop', 10), ('loc', 100), ('sha', 10), ('shz', 100)):
        m = re.search(rf'-{key}(\d+)', k)
        if m:
            k, kw[dict(shz='sh0').get(key, key)] = k.replace(m.group(0), ''), int(m.group(1)) / sc
    return k, dict(cbf=cbf, **kw)


def _job(a):
    try:
        k, kw = parse(a[3])
        return dict(ver=VER, req=a[3], blind=int(BLIND.any()), **run(a[0], a[1], a[2], k, **kw))
    except Exception as e:                                            # noqa: BLE001
        import traceback
        return dict(fam=a[0], name=a[1], seed=a[2], method=a[3], err=repr(e), tb=traceback.format_exc()[-600:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fam', default='basic')
    ap.add_argument('--names', default='')
    ap.add_argument('--seeds', default='1-4')
    ap.add_argument('--methods', default='none,old')
    ap.add_argument('--jobs', type=int, default=1)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    SD = [s for r in a.seeds.split(',') for s in range(int(r.split('-')[0]), int(r.split('-')[-1]) + 1)]
    J = [(f, n, s, m) for s in SD for f in a.fam.split(',') for n in CASES[f] if not a.names or n in a.names.split(',') for m in (a.methods.split(';') if ';' in a.methods or '@' in a.methods else a.methods.split(','))]
    if a.out and os.path.exists(a.out):                               # 接續：輸出檔裡已經有的（同一條路線、同一個方法字串）就跳過
        done = {(r['fam'], r['name'], r['seed'], r['req']) for r in map(json.loads, open(a.out)) if 'req' in r and 'err' not in r}
        J = [j for j in J if j not in done]
    import multiprocessing as mp
    t0, res = time.time(), []
    f = open(a.out, 'a') if a.out else None
    with mp.get_context('fork').Pool(a.jobs, maxtasksperchild=1) as P:
        for o in P.imap_unordered(_job, J):
            res.append(o)
            if f:
                f.write(json.dumps(o, ensure_ascii=False) + '\n')
                f.flush()
            if 'err' in o:
                print('錯誤', o['fam'], o['name'], o['seed'], o['method'], o['err'], o['tb'], flush=True)
    print(f'{len(res)} 趟，牆鐘 {time.time() - t0:.0f} s')
    table([o for o in res if 'err' not in o])


def table(R):
    import collections
    D = collections.defaultdict(list)
    for o in R:
        D[(o['fam'], o['name'], o['method'])].append(o)
    print('情境             方法       到達   乾淨   撞行人 撞靜物  時間s  最近行人m(中位)  往回m  轉向rad 停頓s  加速度  換選擇  層ms p50/p99')
    for (fa, na, m), v in sorted(D.items(), key=lambda x: (x[0][0], x[0][1])):
        g = lambda k: np.array([o[k] for o in v], float)              # noqa: E731
        T = [o['T'] for o in v if o['ok']]
        print(f"{fa + '/' + na:<16} {m:<9} {int(g('ok').sum()):>2}/{len(v):<3} {int(g('clean').sum()):>2}/{len(v):<3} {int(g('hit_dyn').sum()):>3}   {int(g('hit_sta').sum()):>3}   "
              f"{np.mean(T) if T else float('nan'):6.1f}   {np.median(g('clr_dyn')):5.2f}          {g('back').mean():5.2f}  {g('turn').mean():5.1f}  {g('stop').mean():5.1f}  {g('acc').mean():.3f}  {g('sw').mean():4.1f}   {g('ms50').mean():.2f}/{g('ms99').max():.1f}")


if __name__ == '__main__':
    main()
