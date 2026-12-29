"""把雷射修正接進模擬世界（12/27；D2_LASER_ODO=1，預設關）：控制端拿到的底盤位置＝輪子里程（可含 D2_ODO_ERR 的誤差）再乘上一個慢慢更新的修正量。
輪子里程每一步都有、很平順；雷射每 0.1 秒算一次「真正在哪」⇒ 兩者的差當修正量，用 TAU 秒平順地補進去，控制器不會看到位置跳一下。
用法同 odo_err.OdoErr：qc = o.step(真的底盤位置, 步長, 開始了沒, t)；每張掃描 o.scan(距離陣列, t)。"""
import math
import os

import numpy as np

from scan_odo import ScanOdo


def _T(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0.0, 0.0, 1.0]])


def _q(T):
    return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])


class LaserOdo:
    TAU_REL, T_REL = 1.0, 3.0                                             # 放開之後 T_REL 秒內補得慢一點（TAU_REL）
    HOLD = os.environ.get('LASER_HOLD', '1') == '1'                       # 12/27：手抓著固定的東西（門把、抽屜把手）時先不補修正：光達位置每秒會晃幾 mm，閉鏈時晃動會直接變成手跟把手的誤差（快速模擬 B8 關門 r_dev 8–10 mm 失敗）
    ARC = os.environ.get('LASER_ARC', '1') == '1'                         # 12/27：手抓著門把時用門把定位：手離門軸（控制端座標的原點）的距離固定 ⇒ 每一步把估計位置拉回那個圓上；沿門開關方向與車頭角度用光達慢慢補（TAU_ARC）。停住不補時，關門 9 秒輪子誤差會累積到 20–30 mm
    TAU_ARC = 1.0
    LINE = os.environ.get('LASER_LINE', '0') == '1'                       # 12/30：手抓著抽屜把手時用滑軌定位：抽屜只會沿拉的方向動 ⇒ 每一步把手拉回「抓住那一刻的位置＋拉的方向」那條直線（左右不會跑）；沿滑軌方向與車頭角度用光達慢慢補（TAU_ARC）。關＝0：抓著時只靠輪子（原行為）
    TAU, SIGMA = 0.20, 0.015                                              # 補進去要多久（s）；每道雷射加的雜訊（m，一倍標準差）

    def __init__(self, base, amin, inc, seed=0, skip=((0.0, 0.0, 1.05),)):
        """base＝odo_err.OdoErr 或 None（輪子里程完美）；skip＝不拿來比對的圓（門扇掃過的範圍）。"""
        self.base, self.so, self.rng = base, ScanOdo(amin, inc, skip=skip), np.random.default_rng(7000 + seed)
        self.C, self.Ct, self.qw, self.n, self.log, self.ms = np.eye(3), np.eye(3), None, 0, [], []; self.hold, self.t_rel = False, 1e9; self.r0 = None; self.h0 = None       # C：輪子里程座標 → 修正後座標（現在用的）；Ct：最新一張掃描算出來的

    def step(self, q, dt, begin=False, t=None, hand=None, line=None):
        """hand＝手在車子座標的平面位置 (x, y)，只在手抓著門把或抽屜把手時給（其他時候 None）；line＝抽屜拉的方向（控制端座標的單位向量 x, y，視覺估的），只在抓著抽屜時給。"""
        qw = np.asarray(q, float)[:3].copy() if self.base is None else self.base.step(q, dt, begin, t)
        # 往最新修正量靠一小步。以車子所在位置為中心換算，免得一點點角度差在離原點 10 m 的地方變成一大段平移
        hd = self.HOLD and self.hold; lin = hd and self.LINE and hand is not None and line is not None; arc = hd and self.ARC and hand is not None and line is None; self.t_rel = 0.0 if hd else self.t_rel + dt; k_ = min(dt / self.TAU_ARC, 1.0) if (arc or lin) else 0.0 if hd else min(dt / (self.TAU_REL if self.t_rel < self.T_REL else self.TAU), 1.0)
        self.qw = qw; W = _T(qw); now = self.C @ W; d = _q(np.linalg.inv(now) @ (self.Ct @ W)) * k_; now = now @ _T(d)
        if arc:
            h = now[:2, 2] + now[:2, :2] @ np.asarray(hand, float)[:2]; r = float(np.hypot(*h))
            if self.r0 is None:
                self.r0 = r                                               # 抓住那一刻手離門軸多遠（之後不變）
            elif r > 0.2:
                now[:2, 2] += h * (self.r0 / r - 1.0)
        else:
            self.r0 = None
        if lin:
            h = now[:2, 2] + now[:2, :2] @ np.asarray(hand, float)[:2]
            if self.h0 is None:
                self.h0 = h.copy()                                        # 抓住那一刻手在哪（之後左右不變）
            n_ = np.array([-float(line[1]), float(line[0])]); n_ = n_ / np.hypot(*n_); now[:2, 2] -= float((h - self.h0) @ n_) * n_
        else:
            self.h0 = None
        self.C = now @ np.linalg.inv(W); qc = _q(now)
        qc[2] = qw[2] + (qc[2] - qw[2] + math.pi) % (2 * math.pi) - math.pi; self.n += 1
        if t is not None and self.n % 5 == 0:
            self.log.append([round(float(t), 3), *[round(float(x), 5) for x in np.asarray(q, float)[:3]], *[round(float(x), 5) for x in qc]])
        return qc

    def scan(self, r, t=None):
        import time
        if self.qw is None:
            return
        w = time.perf_counter(); r = np.array([x if math.isfinite(x) else np.inf for x in r], float); r = r + self.rng.normal(0, self.SIGMA, len(r))
        qL = self.so.step(self.qw, r)
        self.Ct = _T(qL) @ np.linalg.inv(_T(self.qw))
        self.ms.append((time.perf_counter() - w) * 1e3)

    def dump(self):
        return dict(cfg=dict(laser=dict(TAU=self.TAU, SIGMA=self.SIGMA), wheel=None if self.base is None else self.base.cfg), log=self.log, ms=dict(p50=float(np.median(self.ms)) if self.ms else None, p99=float(np.percentile(self.ms, 99)) if self.ms else None), n_kf=len(self.so.kf))


def wrap(base, amin, inc):
    """D2_LASER_ODO=1 ⇒ 把輪子里程（base，可為 None）包上雷射修正；沒設 ⇒ 原樣回傳 base。"""
    if os.environ.get('D2_LASER_ODO', '0') != '1':
        return base
    return LaserOdo(base, amin, inc, seed=0 if base is None else base.cfg['seed'])
