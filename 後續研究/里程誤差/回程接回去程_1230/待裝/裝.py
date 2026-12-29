"""把三個改動裝進程式（都用開關，預設關＝原行為）：
  LASER_OLD=1    光達修正優先對到最早記下的 8 張掃描，走過的地方不再加新的 ⇒ 走回門邊時接回去程的位置
  LASER_ANCHOR=1 第一次抓住門把那一刻，用「手應該在門把的哪裡」（門的規格＋抓法）算出自己偏了多少；放手退開後慢慢補回來，回程就照已知位置去抓門把
  LASER_DOORPHI=1 手抓著門把時，門的角度由手繞門軸轉了多少來算（實機沒有門角感測器，也只能這樣）；放手後 2 秒內不補光達修正，等手退開
用法：裝.py <evaluation 資料夾> <輸出資料夾>；找不到要換的那幾行就停。"""
import sys, os
A,B=sys.argv[1:3]
def do(f,pairs):
    s=open(os.path.join(A,f)).read()
    for a,b in pairs:
        assert s.count(a)==1,(f,s.count(a),a[:100]); s=s.replace(a,b)
    p=os.path.join(B,f); os.makedirs(os.path.dirname(p),exist_ok=True); compile(s,p,'exec'); open(p,'w').write(s)
do('scan_odo.py',[
("import math\nimport numpy as np\n","import math\nimport os\nimport numpy as np\n"),
("    R_MAX, IT = 8.0, 10\n","    R_MAX, IT = 8.0, 10\n    OLD = os.environ.get('LASER_OLD', '0') == '1'   # 12/30：優先對到 KF_R 以內最早的 OLD_N 張、走過的地方不再加新的 ⇒ 走回來時接回第一次經過的位置（原本新舊混著用，繞一圈回門邊的偏差收不回來）；關＝原行為\n    OLD_N = 8\n"),
("        d = np.array([np.hypot(*(k[0][:2] - self.q[:2])) for k in self.kf]); o = np.argsort(d); o = tuple(sorted(int(i) for i in o[:self.KF_N] if d[i] < self.KF_R)) or (len(self.kf) - 1,)\n",
 "        d = np.array([np.hypot(*(k[0][:2] - self.q[:2])) for k in self.kf]); o = np.argsort(d); o = tuple(sorted(int(i) for i in o[:self.KF_N] if d[i] < self.KF_R)) or (len(self.kf) - 1,)\n        if self.OLD:\n            c_ = np.flatnonzero(d < self.KF_R)[:self.OLD_N]; o = tuple(int(i) for i in c_) if len(c_) >= 2 else o   # 編號小＝早\n"),
("for k in self.kf[-40:]) > self.KF_D and nin > 40:","for k in (self.kf if self.OLD else self.kf[-40:])) > self.KF_D and nin > 40:"),
])
do('odo_laser.py',[
("class LaserOdo:\n",'''ANCHOR = os.environ.get('LASER_ANCHOR', '0') == '1'                       # 12/30：控制器把門軸當成座標原點。走到門邊時自己的位置已經偏幾 mm ⇒ 看到的門把跟著偏、門軸不會 ⇒ 門轉 85° 之後，回程去抓門把就伸得太淺或太深（5 趟抓空）。
#   做法：第一次抓住門把那一刻，手在哪是知道的（ANC_XY）⇒ 跟自己以為的位置相減＝偏了多少；放手 T_KEEP 秒、手退開之後用 ANC_TAU 秒慢慢補回來，回程就照 ANC_XY 轉到當時的門角去抓。關＝原行為
ANC_XY = tuple(float(x) for x in os.environ.get('LASER_ANC_XY', '0.8003,-0.0367').split(','))   # 門關著時，抓好門把的手在門軸座標的位置（m）：門把 (0.80, −0.04)＋手比桿心深 3.3 mm（規劃的抓法；沒誤差的 40 趟實際散布 0.07 mm）
DOORPHI = os.environ.get('LASER_DOORPHI', '0') == '1'                     # 12/30：手抓著門把時，門角＝手繞門軸轉了多少（見 DoorAngle）；放手後 T_KEEP 秒內不補光達修正。關＝原行為
T_KEEP = 2.0


def anchor_hand(phi):
    """門開 phi（rad）時，抓好門把的手在門軸座標的平面位置。"""
    c, s = math.cos(phi), math.sin(phi)
    return np.array([c * ANC_XY[0] + s * ANC_XY[1], -s * ANC_XY[0] + c * ANC_XY[1]])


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
'''),
("self.r0 = None; self.h0 = None       #","self.r0 = None; self.h0 = None; self.D, self.e1, self.buf, self.keep = np.zeros(2), None, [], False       # D：抓門把時算出來的校正量（已補進去的）、e1：要補的、buf：最近 1 秒的掃描位置、keep：剛放開門把；"),
("        hd = self.HOLD and self.hold; lin =","        if self.keep and not self.hold and self.t_rel >= T_KEEP - 1e-9:\n            self.keep = False\n        hd = self.HOLD and (self.hold or self.keep); lin ="),
("self.t_rel = 0.0 if hd else self.t_rel + dt;","self.t_rel = 0.0 if self.HOLD and self.hold else self.t_rel + dt;"),
("        self.qw = qw; W = _T(qw); now = self.C @ W; d = _q(","        if ANCHOR and self.e1 is not None and not hd:\n            dD = (self.e1 - self.D) * min(dt / 1.0, 1.0); self.D = self.D + dD; M_ = _T([-dD[0], -dD[1], 0.0]); self.C, self.Ct = M_ @ self.C, M_ @ self.Ct\n        self.qw = qw; W = _T(qw); now = self.C @ W; d = _q("),
("            if self.r0 is None:\n","            if self.r0 is None:\n                self.keep = DOORPHI\n                if ANCHOR and self.e1 is None:\n                    h_ = np.median([(T_ @ W @ np.r_[np.asarray(hand, float)[:2], 1.0])[:2] for T_ in self.buf[-10:]] or [h], axis=0); e_ = h_ - np.array(ANC_XY); self.e1 = e_ if float(np.hypot(*e_)) < 0.03 else np.zeros(2)   # 最近 1 秒的光達位置取中位數；偏超過 3 cm ⇒ 當看錯，不補\n"),
("        self.Ct = _T(qL) @ np.linalg.inv(_T(self.qw))\n","        self.Ct = _T([-self.D[0], -self.D[1], 0.0]) @ _T(qL) @ np.linalg.inv(_T(self.qw)); self.buf.append(self.Ct); self.buf = self.buf[-10:]\n"),
("n_kf=len(self.so.kf))","n_kf=len(self.so.kf), old=bool(self.so.OLD), anchor=None if self.e1 is None else [round(float(x), 5) for x in self.e1])"),
])
s_hold="hand': K.fk(np.r_[0.0, 0.0, 0.0, q[3:9]], 'link_tcp')[:2, 3] if ((bound and not released and not dr_bound)"
do('isaac_m8_house_d2.py',[
("            phi_now = door_q()\n            node.n_now = n_now\n","            phi_now = door_q()\n            phi_c_ = phi_now if ODO is None or _ODL is None or not _ODL.DOORPHI else DANG.step(phi_now, K.fk(qc, 'link_tcp')[:2, 3] if (bound and not released and not dr_bound) else None, DT)   # LASER_DOORPHI：手抓著門把時，給控制器的門角由手的位置算；紀錄與判定仍用真的門角\n            node.n_now = n_now\n"),
("*[float(x) for x in qc], float(phi_now), float(jp[f1])","*[float(x) for x in qc], float(phi_c_), float(jp[f1])"),
("    ODO = ODO if _ODL is None else _ODL.wrap(ODO, SCAN_MIN, SCAN_INC)\n","    ODO = ODO if _ODL is None else _ODL.wrap(ODO, SCAN_MIN, SCAN_INC)\n    DANG = None if _ODL is None else _ODL.DoorAngle()\n"),
])
do('door_close_ctrl.py',[
("import door_pass_ctrl as P\n","import door_pass_ctrl as P\nfrom odo_laser import ANCHOR, anchor_hand as ANCHOR_HAND             # 12/30 LASER_ANCHOR（預設關）\n"),
("        super().__init__(src, t0, app)\n","        if ANCHOR:                                                    # LASER_ANCHOR：位置在第一次抓住門把時校正過了 ⇒ 直接照門把的已知位置（轉到現在的門角）去抓\n            app['T_grasp'] = np.asarray(app['T_grasp'], float); app['T_grasp'][:2, 3] = ANCHOR_HAND(phi_c); app['T_grasp'] = app['T_grasp'].tolist()\n        super().__init__(src, t0, app)\n"),
])
do('motm_dry/stub_isaac_d2.py',[
("os.environ.get('STUB_ODO', '').split(',')","(os.environ.get('STUB_ODO') or os.environ.get('D2_ODO_ERR', '')).split(',')"),
("LASER = _ODL.LaserOdo(None, WN.SCAN_MIN, WN.SCAN_INC, seed=ODO['seed']); self.ql = self.qo.copy()","LASER = _ODL.LaserOdo(None, WN.SCAN_MIN, WN.SCAN_INC, seed=ODO['seed']); self.ql = self.qo.copy(); self.dang = _ODL.DoorAngle() if _ODL.DOORPHI else None"),
("*[float(x) for x in np.r_[self.bo(), self.q[3:]]], self.phi, self.fing","*[float(x) for x in np.r_[self.bo(), self.q[3:]]], self.phi if getattr(self, 'dang', None) is None else self.dang.step(self.phi, K.fk(np.r_[self.bo(), self.q[3:9]], 'link_tcp')[:2, 3] if isinstance(self.bind, dict) else None, PHYS), self.fing"),
])
