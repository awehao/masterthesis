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


ANCHOR = os.environ.get('LASER_ANCHOR', '0') == '1'                       # 12/30：控制器把門軸當成座標原點。走到門邊時自己的位置已經偏幾 mm ⇒ 看到的門把跟著偏、門軸不會 ⇒ 門轉 85° 之後，回程去抓門把就伸得太淺或太深（5 趟抓空）。
#   做法：第一次抓住門把那一刻，手在哪是知道的（ANC_XY）⇒ 跟自己以為的位置相減＝偏了多少；放手 T_KEEP 秒、手退開之後用 ANC_TAU 秒慢慢補回來，回程就照 ANC_XY 轉到當時的門角去抓。關＝原行為
ANC_XY = tuple(float(x) for x in os.environ.get('LASER_ANC_XY', '0.8003,-0.0367').split(','))   # 門關著時，抓好門把的手在門軸座標的位置（m）：門把 (0.80, −0.04)＋手比桿心深 3.3 mm（規劃的抓法；沒誤差的 40 趟實際散布 0.07 mm）
DOORPHI = os.environ.get('LASER_DOORPHI', '0') == '1'                     # 12/30：手抓著門把時，門角＝手繞門軸轉了多少（見 DoorAngle）；放手後 T_KEEP 秒內不補光達修正。關＝原行為
T_KEEP = 2.0


def anchor_hand(phi):
    """門開 phi（rad）時，抓好門把的手在門軸座標的平面位置。"""
    c, s = math.cos(phi), math.sin(phi)
    return np.array([c * ANC_XY[0] + s * ANC_XY[1], -s * ANC_XY[0] + c * ANC_XY[1]])


HOLD_CLOSE = float(os.environ.get('LASER_HOLD_CLOSE', '0') or 0)          # 12/30：手指開始合就先停止光達修正，到連接好或這麼多秒為止。原本要等連接好才停，合爪 0.8 s 內估計位置會移 1–6 mm（抓門把那次 5.03 mm 超過 5 mm 而停；夾圓柱中位數 3.6 mm）。0＝原行為
_T_CLOSE = [None]


def closing(t, shut, attached):
    """shut＝手指命令是合的；attached＝已經夾住東西。回 True ⇒ 這一步不補修正。"""
    if HOLD_CLOSE <= 0 or not shut:
        _T_CLOSE[0] = None; return False
    if _T_CLOSE[0] is None:
        _T_CLOSE[0] = float(t)
    return not attached and float(t) - _T_CLOSE[0] < HOLD_CLOSE


class DoorAngle:
    """給控制器的門角。手抓著門把時＝抓住那一刻的角度＋手繞門軸（控制端座標原點）轉過的角度，所以「手以為自己在哪」跟「門把以為在哪」一定對得起來；
    原本直接用真的門角，控制端位置偏 5 mm 時兩邊差 5 mm，放手前的核對就不過（4 趟）。放手後維持當時的差 T_KEEP 秒，等手退開再慢慢歸零。"""

    def __init__(self):
        self.off, self.b, self.t_rel = 0.0, None, 1e9

    def step(self, phi, hand, dt):
        """phi＝模擬給的門角；hand＝抓著門把時手在控制端座標的平面位置（沒抓＝None）。"""
        if hand is not None:
            az = math.atan2(float(hand[1]), float(hand[0])); self.b = self.b or (az, float(phi) + self.off)
            self.off = self.b[1] - ((az - self.b[0] + math.pi) % (2 * math.pi) - math.pi) - float(phi); self.t_rel = 0.0
        else:
            self.b = None; self.t_rel += dt
            if self.t_rel > T_KEEP:
                self.off -= self.off * min(dt / 0.5, 1.0)
        return float(phi) + self.off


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
        self.C, self.Ct, self.qw, self.n, self.log, self.ms = np.eye(3), np.eye(3), None, 0, [], []; self.hold, self.t_rel = False, 1e9; self.r0 = None; self.h0 = None; self.D, self.e1, self.buf, self.keep = np.zeros(2), None, [], False       # D：抓門把時算出來的校正量（已補進去的）、e1：要補的、buf：最近 1 秒的掃描位置、keep：剛放開門把； C：輪子里程座標 → 修正後座標（現在用的）；Ct：最新一張掃描算出來的

    def step(self, q, dt, begin=False, t=None, hand=None, line=None):
        """hand＝手在車子座標的平面位置 (x, y)，只在手抓著門把或抽屜把手時給（其他時候 None）；line＝抽屜拉的方向（控制端座標的單位向量 x, y，視覺估的），只在抓著抽屜時給。"""
        qw = np.asarray(q, float)[:3].copy() if self.base is None else self.base.step(q, dt, begin, t)
        # 往最新修正量靠一小步。以車子所在位置為中心換算，免得一點點角度差在離原點 10 m 的地方變成一大段平移
        if self.keep and not self.hold and self.t_rel >= T_KEEP - 1e-9:
            self.keep = False
        hd = self.HOLD and (self.hold or self.keep); lin = hd and self.LINE and hand is not None and line is not None; arc = hd and self.ARC and hand is not None and line is None; self.t_rel = 0.0 if self.HOLD and self.hold else self.t_rel + dt; k_ = min(dt / self.TAU_ARC, 1.0) if (arc or lin) else 0.0 if hd else min(dt / (self.TAU_REL if self.t_rel < self.T_REL else self.TAU), 1.0)
        if ANCHOR and self.e1 is not None and not hd:
            dD = (self.e1 - self.D) * min(dt / 1.0, 1.0); self.D = self.D + dD; M_ = _T([-dD[0], -dD[1], 0.0]); self.C, self.Ct = M_ @ self.C, M_ @ self.Ct
        self.qw = qw; W = _T(qw); now = self.C @ W; d = _q(np.linalg.inv(now) @ (self.Ct @ W)) * k_; now = now @ _T(d)
        if arc:
            h = now[:2, 2] + now[:2, :2] @ np.asarray(hand, float)[:2]; r = float(np.hypot(*h))
            if self.r0 is None:
                self.keep = DOORPHI
                if ANCHOR and self.e1 is None:
                    h_ = np.median([(T_ @ W @ np.r_[np.asarray(hand, float)[:2], 1.0])[:2] for T_ in self.buf[-10:]] or [h], axis=0); e_ = h_ - np.array(ANC_XY); self.e1 = e_ if float(np.hypot(*e_)) < 0.03 else np.zeros(2)   # 最近 1 秒的光達位置取中位數；偏超過 3 cm ⇒ 當看錯，不補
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
        self.Ct = _T([-self.D[0], -self.D[1], 0.0]) @ _T(qL) @ np.linalg.inv(_T(self.qw)); self.buf.append(self.Ct); self.buf = self.buf[-10:]
        self.ms.append((time.perf_counter() - w) * 1e3)

    def dump(self):
        return dict(cfg=dict(laser=dict(TAU=self.TAU, SIGMA=self.SIGMA), wheel=None if self.base is None else self.base.cfg), log=self.log, ms=dict(p50=float(np.median(self.ms)) if self.ms else None, p99=float(np.percentile(self.ms, 99)) if self.ms else None), n_kf=len(self.so.kf), old=bool(self.so.OLD), anchor=None if self.e1 is None else [round(float(x), 5) for x in self.e1])


def wrap(base, amin, inc):
    """D2_LASER_ODO=1 ⇒ 把輪子里程（base，可為 None）包上雷射修正；沒設 ⇒ 原樣回傳 base。"""
    if os.environ.get('D2_LASER_ODO', '0') != '1':
        return base
    return LaserOdo(base, amin, inc, seed=0 if base is None else base.cfg['seed'])
