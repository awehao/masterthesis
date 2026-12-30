#!/usr/bin/env python3
"""回程關門（Howard 11/19「都差不多可以開始做關門了」「回程推開穿過後再關門」）：從臥室側夾回門扇把手、整車繞鉸鏈共轉把門帶回關閉、放手退出、返回。
同一個 gmpc_wb 實例（承接前一個取物控制器：mpc、設定點、在途管線、前一筆命令、導航前端輸入）；停止尾段、候選核對沿用 DoorPassCtrl（淨空含門扇，門角＝實測）。
把手位姿：去程開門綁定時的視覺把手位姿 T_WH0（門角 PHI0）＋門機構（鉸鏈軸）＋**本段門角**（門扇深度偵測 door_leaf_detect，監督融合後隨封包給），
  T_grasp＝W.handle_pose(T_WH0, φ_c)·T_HE（T_HE＝去程綁定時的實測抓持變換，同一種抓法）。
階段：
  UNFOLD    關節空間展開到封包給的抓持構型 q_c（＝去程開門結束的抓持構型繞鉸鏈共轉到 φ_c；手臂關節相同）；底盤照導航前端往抓持底盤位。
  APPROACH  同 TablePickCtrl（TCP 沿接近軸到 T_grasp，到位 ≤5 mm／3°）。
  CLOSE／CONFIRM  手指閉合；把手夾持證據同抽屜（開度帶＋合力）⇒ door_bind（執行端 FixedJoint 夾爪↔門扇）。
  BIND      等執行端綁定生效回報。
  SWING     共轉關門：門角參考 φ_ref(t)＝φ_c → PHI_GOAL 最小急動（T_SWING）；底盤參考＝綁定瞬間底盤位姿繞鉸鏈（原點、+z）轉 −(φ_ref−φ_c)；
            手臂相對底盤保持（tcp_rel_base、q_post＝綁定瞬間構型）⇒ 剛體共轉、閉鏈自然成立（離線：第二十六趟 85° 構型共轉到 2°，淨空／輪速／限位全過）。
            完成＝名目時間到且實測門角 ≤ PHI_GOAL＋PHI_TOL ⇒ door_release。
  UNBIND／FINGERS／RETREAT／STOW  同穿門段（解除回報、張爪 ≥8.5 mm、沿接近軸退 0.10、關節收臂）⇒ 事件 pick_door_closed ⇒ RETURN（監督送起點目標）。
不宣稱：門扇開度由視覺量（形狀模型＝已知門）；抓持與綁定為理想連接；共轉關門手臂不動，非最佳化軌跡；門無閂，放手後可能漂移（另記真值）。"""
import math
import os

import numpy as np

import door_pick_ctrl as PK
import door_pass_ctrl as P
from odo_laser import ANCHOR, anchor_hand as ANCHOR_HAND             # 12/30 LASER_ANCHOR（預設關）

G, XO, XE, K, B, C0, S, W = P.G, P.XO, P.XE, P.K, P.B, P.C0, P.S, P.W
NPH, PHYS, DT, D_STEPS = P.NPH, P.PHYS, P.DT, P.D_STEPS
_T3, _log_R, _exp_R = P._T3, P._log_R, P._exp_R
PHI_GOAL = math.radians(float(os.environ.get('DC_PHI_GOAL_DEG', '2.0')))
PHI_TOL = math.radians(float(os.environ.get('DC_PHI_TOL_DEG', '1.0')))
REGRASP = float(os.environ.get('DC_REGRASP', '0'))                   # 12/30（預設 0＝關）：關門夾門把沒夾牢 ⇒ 張開、再伸深這麼多公尺、再夾一次（最多 1 次；第 1360、1375 趟手指只搭到把手邊緣）
RG_TO_S = 1.2                                                        # 開著再夾一次時，第一次等這麼久沒夾牢就重夾（原本等滿 PK.EVID_TO_S 才停）
TEST_MISS = os.environ.get('DC_TEST_MISS', '0') == '1'               # 只給測試用：第一次故意當成沒夾牢
DEEP = float(os.environ.get('DC_DEEP', '0'))                         # 12/30（預設 0＝關）：夾門把多伸這麼多公尺，里程差幾毫米時手指才不會只搭到把手邊緣（第 1360 趟）
LEAF_VTOL = float(os.environ.get('DC_LEAF_VTOL', '0'))                 # 12/28 快速模擬 f6_NM_B2t（0＝關）：關門時門扇被追蹤器偏一點地認成移動障礙（只出現 2 拍），避障把底盤推離弧線、閉鏈偏差 8.2 mm 而中止 ⇒ 門扇附近、速度跟門扇那一點相差在此以內（m/s）的也當成門扇；站著或走動的行人不符合，照樣避
CL_R_TOL = float(os.environ.get('DC_CL_R_TOL', '0.008'))             # 共轉停止軌跡閉鏈半徑容差（m）
T_SWING_MIN = float(os.environ.get('DC_T_SWING_MIN', '3.0'))          # 共轉時長下限（s）；實際時長在綁定瞬間依輪速／輪加速度上限算（Howard 11/20：不寫死 14 s）
SWING_V_FRAC, SWING_A_FRAC = float(os.environ.get('DC_SWING_V_FRAC', '0.8')), float(os.environ.get('DC_SWING_A_FRAC', '0.3'))   # 留給追蹤與停止軌跡的餘裕
SWING_RAMP = float(os.environ.get('DC_SWING_RAMP', '0'))               # 12/26 晚（預設 0＝原最小急動）：>0 ⇒ 門角速度平順升這麼多秒 → 等速 → 平順降；輪速上限不變，時間少約 4 s（最小急動的平均速度只有峰值的 53 %）
UNF_QD = float(os.environ.get('DC_UNF_QD', '0.6'))
UNF_PRE = os.environ.get('DC_UNF_PRE', '0') == '1'                    # 12/26 晚（預設關）：手臂展開到把手前 8 cm（抓取線起點）再直線往前夾；原本直接展開到抓握位置，會橫著掃到把手、推動門（第 673 趟推 4° 後夾空）
APP_T_MIN = float(os.environ.get('DC_APP_T_MIN', '0'))                 # 12/26 晚（預設 0＝關）：展開完後伸手的時程照「車還差多遠」重算，最短這麼多秒；原本用出發時的距離算（車早就到了還慢慢伸）
TURN_FIRST = float(os.environ.get('DC_TURN_FIRST', '0'))             # 12/25 夜（a12_C12_s1）：到關門站位時車頭離該有的朝向差超過這個角度（rad）⇒ 手臂先收著，底盤照原本的到站收斂把位置和車頭帶到位；差到這個角度內才展開，
                                                                      #   而且先展開到把手前 d_line（同嚴格停車的預抓構型，按關門站位算）再沿接近軸進去（原：邊轉 98° 邊伸手 ⇒ 手離環境 4 mm 中止；離線重現：只先轉正、仍直接展開到抓握構型，5 種起點有 2 種擦到）。0＝關
TURN_TO_S = 25.0                                                      # 轉正時限（s）
PARK_PRE = float(os.environ.get('DC_PARK_PRE', '0'))                  # 嚴格停車：展開目標＝抓取線後退此距離的預抓構型（0＝抓取線長 d_line）；Isaac 186–201 停穩後關節空間直接展開到 q_c ⇒ 夾爪橫掃撞門扇 85°→75°、閉爪落空（移動中組底盤仍在轉、掃掠路徑不同）
H_FQ, H_FQ_TOL, H_FSUM = 0.0018, 0.0006, 1.0                         # 門把手同 26 mm 橫桿（同抽屜判準）
H_FLOSS_S = 0.5                                                      # 共轉中合力 <H_FSUM 連續超過此時間才判丟失


def _Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def corotate_base(b, dphi):
    """底盤位姿繞鉸鏈（原點）跟著門轉：門角變化 dphi（門扇轉 −dphi）⇒ 位置轉 −dphi、偏航 −dphi。"""
    R = _Rz(-dphi)
    p = R @ np.array([float(b[0]), float(b[1]), 0.0])
    return np.array([p[0], p[1], float(b[2]) - dphi])


class DoorCloseCtrl(PK.TablePickCtrl):
    def __init__(self, src, t0, app):
        """app（odom）：T_grasp、base_goal、q_c（抓持構型手臂關節）、phi_c（本段門角，視覺）、T、T_b、t_l0。"""
        de = getattr(src, 'door_end', None)
        phi_c = float(app['phi_c'])
        b_c = corotate_base(de['b'], phi_c - de['phi'])               # 開門結束抓持構型繞鉸鏈共轉到視覺門角
        app = dict(app, base_goal=[float(x) for x in b_c], T_grasp=(W.handle_pose(src.T_WH0, phi_c) @ np.asarray(src.T_HE, float)).tolist())
        if ANCHOR:                                                    # LASER_ANCHOR：位置在第一次抓住門把時校正過了 ⇒ 直接照門把的已知位置（轉到現在的門角）去抓
            app['T_grasp'] = np.asarray(app['T_grasp'], float); app['T_grasp'][:2, 3] = ANCHOR_HAND(phi_c); app['T_grasp'] = app['T_grasp'].tolist()
        if DEEP != 0.0:
            Td_ = np.asarray(app['T_grasp'], float).copy(); Td_[:3, 3] += DEEP * Td_[:3, 2]; app['T_grasp'] = Td_.tolist()
        super().__init__(src, t0, app)
        self.motm = None
        self.door_geom = app.get('door')                               # 門幾何（里程）：綁定共轉段放進 app_prof ⇒ door_filter 排除門扇點（s97d）
        self.app_tol_z, self.app_v = None, None
        self.T_grasp = np.asarray(app['T_grasp'], float).copy()       # 不加圓柱的 GRASP_DEPTH（同一種門把抓法）
        self.phi_c = phi_c
        self.q_c = np.asarray(de['q'], float).copy()
        self.door_bind, self.door_bound, self.release, self.unbound = False, False, False, False
        self.q_u0, self.T_u, self.b_s0, self.q_s0, self.T_rel_s = None, None, None, None, None
        self.q_ut = None                                               # 展開目標（嚴格停車＝預抓構型；否則 q_c）
        self.phase = 'UNFOLD'
        self._ev('pick_door_close_start', phi_c_deg=round(math.degrees(self.phi_c), 2), T_grasp=[round(float(x), 4) for x in self.T_grasp[:3, 3]])

    def _held_bar(self):
        f, fm = self.finger_force, self.finger_meas
        return f is not None and fm is not None and all(abs(float(x) - H_FQ) <= H_FQ_TOL for x in fm) and float(sum(f)) >= H_FSUM

    def _turn_err(self, yaw):
        return (float(self.app_prof['base_goal'][2]) - float(yaw) + math.pi) % (2 * math.pi) - math.pi

    def _unf_tgt(self):
        return self.q_c if self.q_ut is None else self.q_ut

    def _unf_q(self, t_abs):
        u = XE.minjerk(min(max((self._pt(t_abs) - self.t_ph0) / max(self.T_u, 1e-6), 0.0), 1.0))[0]
        return (1.0 - u) * self.q_u0 + u * self._unf_tgt()

    def _park_pre_q(self, q):
        """停穩底盤上、抓取線後退 d 的手臂構型（DLS，種子 q_c）；不收斂或出界 ⇒ None（退回 q_c）。"""
        d_ = PARK_PRE if PARK_PRE > 0 else self._dl()
        Tg = self._T_line(d_)
        b = np.asarray(q[:3], float)
        qa = self.q_c.copy()
        res = np.inf
        for _ in range(40):
            q9 = np.r_[b, qa]
            Tc = K.fk(q9, 'link_tcp')
            dR = Tg[:3, :3] @ Tc[:3, :3].T
            e = np.r_[Tg[:3, 3] - Tc[:3, 3], 0.5 * np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])]
            res = float(np.linalg.norm(e))
            if res < 1e-9:
                break
            J = K.jacobian(q9, 'link_tcp')[:, 3:9]
            qa = qa + np.linalg.solve(J.T @ J + 1e-8 * np.eye(6), J.T @ e)
        ok = res < 1e-5 and bool(np.all(qa >= XO.LITE6_SAFE.lower)) and bool(np.all(qa <= XO.LITE6_SAFE.upper))
        self._ev('park_pre', d=round(d_, 3), res=float('%.2e' % res), ok=ok, dq=round(float(np.abs(qa - self.q_c).max()), 3))
        return qa if ok else None

    def _swing_T(self, q, dphi):
        """最小急動門角剖面的最短時長：共轉時底盤體速度與門角速度 ω 成正比（位置繞鉸鏈轉、偏航 −ω），
        輪速＝WM·體速度 ⇒ 每單位 ω 的最大輪速 w_u；峰值 ω＝1.875Δφ/T、峰值 α＝5.774Δφ/T² 分別受輪速、輪加速度上限（乘餘裕比例）限制。"""
        LIM = P.G.LIM
        p = np.asarray(q[:2], float); th = float(q[2])
        vw = np.array([p[1], -p[0]])                                  # ω＝1 時世界速度（corotate_base：位置轉 −Δφ）
        c_, s_ = math.cos(th), math.sin(th)
        tw = np.array([c_ * vw[0] + s_ * vw[1], -s_ * vw[0] + c_ * vw[1], -1.0])
        w_u = float(np.abs(np.asarray(LIM.WM) @ tw).max())
        om_max, al_max = SWING_V_FRAC * float(LIM.W_LIM) / w_u, SWING_A_FRAC * float(LIM.WA_LIM) / w_u
        d = abs(float(dphi))
        self._sw = None
        if SWING_RAMP > 0.0:
            Tr = max(SWING_RAMP, 1.875 * om_max / al_max); V = min(om_max, d / Tr)   # 升速段峰值角加速度＝1.875V/Tr ≤ al_max；角度太小升不到上限就只升到 d/Tr
            if d / V + Tr >= T_SWING_MIN:
                self._sw = (V, Tr, d / V + Tr, d)
                return self._sw[2]
        return max(T_SWING_MIN, 1.875 * d / om_max, math.sqrt(5.774 * d / al_max))

    @staticmethod
    def _leaf_like(o, p, ue, un, w, width):
        """障礙物是不是正在轉的門扇：離門扇 0.35 m 內、在門扇長度範圍，且速度跟門扇上那一點一致。"""
        r = float(p @ ue)
        if LEAF_VTOL <= 0.0 or abs(w) * r < LEAF_VTOL or abs(float(p @ un)) > 0.35 or not (-0.05 <= r <= width + 0.10):   # 門扇那一點太慢 ⇒ 跟站著的人分不出來，不排除
            return False
        v = np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))]) - w * r * un
        return float(np.hypot(*v)) <= LEAF_VTOL

    def _phi_ref(self, t_abs):
        if getattr(self, '_sw', None) is not None:
            V, Tr, T, d = self._sw; t_ = min(max(t_abs - self.t_ph0, 0.0), T); I = lambda t: V * Tr * (lambda u: u ** 4 * (2.5 + u * (-3.0 + u)))(t / Tr)   # ∫(10u³−15u⁴+6u⁵)
            f = I(t_) if t_ <= Tr else (d - I(T - t_) if t_ >= T - Tr else V * (t_ - 0.5 * Tr))
            return self.phi_c + f / d * (PHI_GOAL - self.phi_c)
        u = XE.minjerk(min(max((t_abs - self.t_ph0) / self.T_swing, 0.0), 1.0))[0]
        return self.phi_c + u * (PHI_GOAL - self.phi_c)

    def _advance(self, q):
        el = self.t - self.t_ph0
        if self.phase == 'UNFOLD' and P.PARK_STRICT:                    # 嚴格停車：底盤到關門站位停穩前不展開
            self._park_hold_arm = self._park_wait_base(q, 'door_close_unfold')
            if self._park_hold_arm:
                self.t_ph0 = self.t
                self.q_u0 = np.asarray(q[3:], float).copy()
                self.T_u = 1.875 * float(np.abs(self.q_c - self.q_u0).max()) / UNF_QD + 0.5
                return
            if self.q_ut is None and not getattr(self, '_park_pre_done', False):   # 停穩瞬間：展開目標改預抓構型，之後走抓取線（APPROACH）
                self._park_pre_done = True
                self.q_ut = self._park_pre_q(q)
                self.t_ph0, el = self.t, 0.0
                self.q_u0 = np.asarray(q[3:], float).copy()
                self.T_u = 1.875 * float(np.abs(self._unf_tgt() - self.q_u0).max()) / UNF_QD + 0.5
        if self.phase == 'UNFOLD' and TURN_FIRST > 0 and not P.PARK_STRICT and not getattr(self, '_turned', False):
            dy_ = self._turn_err(q[2])
            if abs(dy_) > TURN_FIRST:
                if getattr(self, '_turn_b', None) is None:
                    self._turn_b, self._turn_t0 = np.asarray(q[:3], float).copy(), float(self.t)
                    self._ev('door_close_turn_first', dyaw=round(dy_, 3), dist=round(float(np.hypot(*(np.asarray(q[:2], float) - np.asarray(self.app_prof['base_goal'][:2], float)))), 3))
                self._park_hold_arm, self.t_ph0 = True, self.t           # 手臂剖面凍結在收臂構型
                self.q_u0 = np.asarray(q[3:], float).copy() if self.q_u0 is None else self.q_u0
                self.T_u = 1.875 * float(np.abs(self._unf_tgt() - self.q_u0).max()) / UNF_QD + 0.5
                if self.t - self._turn_t0 > TURN_TO_S:
                    self._stop('door_close_turn_not_reached', dyaw=round(dy_, 3))
                return
            self._turned, self._park_hold_arm = True, False
            if getattr(self, '_turn_b', None) is not None:              # 有先轉過：展開從現在重新起算
                self.t_ph0, el = self.t, 0.0
                self.q_u0 = np.asarray(q[3:], float).copy()
                self.q_ut = self._park_pre_q(np.r_[np.asarray(self.app_prof['base_goal'], float)[:3], self.q_u0])   # 預抓構型：按關門站位算（底盤同時收斂過去）；算不出來 ⇒ None＝原抓握構型
                self.T_u = 1.875 * float(np.abs(self._unf_tgt() - self.q_u0).max()) / UNF_QD + 0.5
                self._ev('door_close_turned', dyaw=round(dy_, 3), s=round(self.t - self._turn_t0, 2))
        if self.phase == 'UNFOLD':
            if self.q_u0 is None and UNF_PRE and self.q_ut is None:
                self.q_ut = self._park_pre_q(np.r_[np.asarray(self.app_prof['base_goal'], float)[:3], np.asarray(q[3:], float)])   # 按關門站位算；算不出來 ⇒ None＝原抓握構型
            if self.q_u0 is None:
                self.q_u0 = np.asarray(q[3:], float).copy()
                self.T_u = 1.875 * float(np.abs(self._unf_tgt() - self.q_u0).max()) / UNF_QD + 0.5
            if el >= self.T_u and float(np.abs(np.asarray(q[3:], float) - self._unf_tgt()).max()) <= 0.03:
                self.T_rel0 = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
                if APP_T_MIN > 0.0 and self.app_prof is not None:
                    d_ = float(np.hypot(*(np.asarray(q[:2], float) - np.asarray(self.app_prof['base_goal'], float)[:2])))
                    self.T_app = min(self.T_app, max(APP_T_MIN, d_ / 0.12 + 2.0)); self.T_b, self.t_l0 = max(1.0, self.T_app - 1.5), max(0.5, self.T_app - 2.5)
                self._goto('APPROACH', unfold_s=round(el, 2), **({} if APP_T_MIN <= 0.0 else dict(T=round(self.T_app, 2), pre=self.q_ut is not None)))
            elif el > self.T_u + PK.PH_TO_S:
                self._stop('door_close_unfold_not_reached')
            return
        if self.phase == 'CONFIRM':
            if getattr(self, '_rg_t', None) is not None:                  # 再夾一次：等手指張開（≥7.5 mm 或 0.8 s）⇒ 目標沿工具軸再深 ⇒ 回閉爪
                fm_ = self.finger_meas
                if (fm_ is not None and float(np.min(fm_)) >= 0.0075) or self.t - self._rg_t > 0.8:
                    self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + REGRASP * self.T_grasp[:3, 2]
                    self._rg_t, self.n_ev = None, 0
                    self._goto('CLOSE', retry=1, dz_mm=round(REGRASP * 1e3, 1))
                return
            self.n_ev = self.n_ev + 1 if self._held_bar() and not (TEST_MISS and not getattr(self, '_rg_n', 0)) else 0
            if self.n_ev * DT >= PK.EVID_S - 1e-9:
                self.door_bind = True                                 # 執行端 FixedJoint 夾爪↔門扇（理想抓持，同去程）
                self.b_anchor = np.asarray(q[:3], float).copy()
                self._goto('BIND', finger=[round(float(x), 5) for x in self.finger_meas], force=[round(float(x), 3) for x in self.finger_force])
            elif el > (RG_TO_S if REGRASP > 0.0 else PK.EVID_TO_S) and REGRASP > 0.0 and not getattr(self, '_rg_n', 0):
                self._rg_n, self._rg_t, self.finger_cmd, self.n_ev = 1, self.t, P.FINGER_OPEN, 0
                self._ev('pick_door_regrasp', finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas], force=None if self.finger_force is None else [round(float(x), 3) for x in self.finger_force])
            elif el > PK.EVID_TO_S:
                self._stop('door_close_grasp_evidence_timeout', finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas])
            return
        if self.phase == 'BIND':
            if self.door_bound:
                Tc_ = K.fk(q, 'link_tcp')                              # 綁定瞬間以實際抓持重新對準淨空模型的把手（同開門綁定；s87d：沿用去程把手位姿 ⇒ 共轉中夾爪殼–橫桿壓在 5 mm 門檻）
                T_WH_now = Tc_ @ np.linalg.inv(np.asarray(self.T_HE, float))
                self.T_WH0 = W.Rz4(float(self.phi_now) - W.PHI0) @ T_WH_now
                if self.finger_meas is not None:
                    W.FINGER_Q = (float(self.finger_meas[0]), float(self.finger_meas[1]))
                self.b_s0, self.q_s0 = np.asarray(q[:3], float).copy(), np.asarray(q[3:], float).copy()
                self.T_rel_s = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
                self.phi_c = float(self.phi_now)                       # 綁定瞬間實測門角起算
                self.T_swing = self._swing_T(q, PHI_GOAL - self.phi_c)   # 依限制算的最短共轉時長
                if self.door_geom is not None:
                    self.app_prof = dict(base_goal=list(self.app_prof['base_goal']) if self.app_prof else None, door=self.door_geom)   # 綁定後門扇是操作對象：門扇點不進 CBF（門的碰撞由門專屬淨空核對負責，同去程）
                self._goto('SWING', phi_deg=round(math.degrees(self.phi_c), 2), T_swing=round(self.T_swing, 2))
            elif el > P.UNBIND_TO_S:
                self._stop('door_bind_ack_timeout')
            return
        if self.phase == 'SWING':
            if el >= self.T_swing and float(self.phi_now) <= PHI_GOAL + PHI_TOL:
                self.release = True
                self.b_anchor = np.asarray(q[:3], float).copy()
                self._ev('pick_door_swung', phi_deg=round(math.degrees(float(self.phi_now)), 2))
                self._goto('UNBIND')
            elif el > self.T_swing + PK.PH_TO_S:
                self._stop('door_close_not_reached', phi_deg=round(math.degrees(float(self.phi_now)), 2))
            f_, fm_ = self.finger_force, self.finger_meas
            pos_ok = fm_ is not None and all(abs(float(x) - H_FQ) <= H_FQ_TOL for x in fm_)
            if f_ is not None and float(sum(f_)) >= H_FSUM:
                self._t_force_ok = self.t
            t_fo = getattr(self, '_t_force_ok', None)
            if t_fo is None:
                self._t_force_ok = t_fo = self.t
            if not pos_ok or (not self.door_bound and self.t - t_fo > H_FLOSS_S):   # Isaac 49／50：綁定（理想連接 FixedJoint）後由接頭承力、手指接觸力可為 0 ⇒ 綁定後只看開度（同抽屜拉開）；力判準只在綁定前（須揭露理想連接）
                self._stop('lost_handle_during_close', pos_ok=bool(pos_ok), force_low_s=round(self.t - t_fo, 2))
            return
        if self.phase == 'UNBIND':
            if self.unbound:
                self.finger_cmd = P.FINGER_OPEN
                self._goto('FINGERS')
            elif el > P.UNBIND_TO_S:
                self._stop('door_unbind_ack_timeout')
            return
        if self.phase == 'FINGERS':
            fm = self.finger_meas
            if fm is not None and min(fm) >= P.FINGER_OK:
                Tc = K.fk(q, 'link_tcp')
                self.T_rel_r0 = np.linalg.inv(_T3(q[:3])) @ Tc
                self.dvec_b = _T3(self.b_anchor)[:3, :3].T @ (-P.S_RET * Tc[:3, 2])
                self._goto('RETREAT')
            elif el > P.FINGER_TO_S:
                self._stop('finger_open_timeout')
            return
        if self.phase == 'RETREAT':
            T_now = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
            moved = float(np.dot(T_now[:3, 3] - self.T_rel_r0[:3, 3], self.dvec_b)) / P.S_RET
            if el >= P.T_RET and moved >= 0.9 * P.S_RET:
                self.binned = True                                    # RETURN 段不再要求持物證據
                self._ev('pick_door_closed', phi_deg=round(math.degrees(float(self.phi_now)), 2))
                self._bin_start(q, 'BIN_STOW')                        # 關節收臂回導航姿勢 ⇒ pick_stowed ⇒ RETURN
            elif el > P.T_RET + P.PH_EXTRA_TO_S:
                self._stop('door_close_retreat_not_reached', retreat_m=round(moved, 4))
            return
        super()._advance(q)                                           # APPROACH／CLOSE／BIN_STOW／RETURN

    def _sweep(self, q, u, extra, j0, u_from, rec):
        """綁定共轉中（SWING）：停止軌跡上門扇跟著夾爪轉（理想連接＝剛性），每個取樣點的門角由該點 TCP 繞鉸鏈（原點）的方位角換算
        φ_s＝φ_now−(ang_s−ang_now)（同 corotate_base 的方向）；s87d／s94d：沿用固定 φ_now ⇒ 停止軌跡中夾爪相對靜止的橫桿移動，
        隨共轉加速壓到 shell_bar 5 mm 門檻。其他段照原核對。"""
        if self.phase != 'SWING' or not self.door_bound:
            return super()._sweep(q, u, extra, j0, u_from, rec)
        P_ = P
        Q, _, _ = P_.XE.stop_traj_exit(q, self.s, self.pipe, u, u_from, j0, self.cfg, extra, rec=rec)
        if rec is not None and any(np.any(r_[0] < self.lim_lo - 1e-9) or np.any(r_[0] > self.lim_hi + 1e-9) for r_ in rec):
            return dict(why='setpoint_limit'), 0
        p0 = K.fk(np.asarray(q, float), 'link_tcp')[:3, 3]
        a0 = math.atan2(float(p0[1]), float(p0[0]))
        r0 = float(np.hypot(p0[0], p0[1]))
        n, prev = 0, None
        for qs in Q:
            if prev is not None and float(np.abs(qs - prev).max()) < 1e-7:
                continue
            prev = qs
            ps = K.fk(np.asarray(qs, float), 'link_tcp')[:3, 3]
            da = (math.atan2(float(ps[1]), float(ps[0])) - a0 + math.pi) % (2 * math.pi) - math.pi
            c = P_.CF.clear_door_fast(np.r_[qs, float(self.phi_now) - da], self.T_WH0)
            n += 1
            for k in P_.KEYS:
                self.clear_min[k] = min(self.clear_min[k], float(c[k]))
            bad = [k for k in P_.KEYS if k != 'shell_bar' and c[k] < P_.W.THR[k]]   # 綁定中橫桿與夾爪剛性相連，殼–桿距離恆定，不核（s123d：停止軌跡平移／轉動減速率不同 ⇒ 以位置換算門角時誤報 5 mm）
            r_dev = abs(float(np.hypot(ps[0], ps[1])) - r0)                 # 閉鏈相容：停止軌跡上夾爪離鉸鏈距離不變（否則綁定與鉸鏈互拉）
            if r_dev > CL_R_TOL:
                return dict(why='closure', r_dev_mm=round(r_dev * 1e3, 2)), n
            if bad:
                return dict(why='clearance', bad=bad, at={k: round(float(c[k]), 4) for k in P_.KEYS}, who={k: str((c.get('who') or {}).get(k)) for k in bad}), n
        return None, n

    def _solve(self, q):
        if self.phase in ('APPROACH', 'CLOSE') or self.phase.startswith('BIN_') or self.phase == 'RETURN':
            return super()._solve(q)
        qp, sp = self._pred(q)
        t_eff = self.t + D_STEPS * PHYS
        X, xi, obs, umin0, src = G.MovingGraspCtrl.nav_window(self, q, qp)
        if obs is None:
            return None, 'nav_obstacles_stale'
        q_post, tcp_rel, w_p = None, True, C0.W_NEAR
        if self.phase == 'UNFOLD':
            qs = [self._unf_q(t_eff + k * DT) for k in range(XO.N + 1)]
            Ts = [K.fk(np.r_[np.zeros(3), qk], 'link_tcp') for qk in qs]
            q_post, w_p = np.array(qs[1:]), C0.W_FAR
        elif self.phase == 'SWING':
            X = [XO.from_xytheta(*corotate_base(self.b_s0, self._phi_ref(t_eff + k * DT) - self.phi_c)) for k in range(XO.N + 2)]
            xi = []                                                   # 參考體速度＝相鄰參考位姿的相對運動 /DT（s102d：xi 全零 ⇒ 速度被壓、位置落後 0.2 m、偏航落後，夾爪相對把手轉）
            for k in range(XO.N + 1):
                T1 = np.linalg.inv(X[k]) @ X[k + 1]
                xi.append(np.array([T1[0, 2] / DT, T1[1, 2] / DT, math.atan2(T1[1, 0], T1[0, 0]) / DT]))
            X = X[:XO.N + 1]
            Ts = [self.T_rel_s] * (XO.N + 1)
            q_post = np.tile(self.q_s0, (XO.N, 1))
            umin0, src = float('nan'), 'corotate'
            obs = [o_ for o_ in obs if not o_.get('static')]               # 綁定共轉：牆／門框由全身淨空核對（env）負責，靜態牆點不進 CBF（s99d：牆點擋住底盤繞鉸鏈的位置、只有偏航跟上 ⇒ 夾爪相對把手轉、門又被拉開）；行人等動態障礙照舊
            if self.door_geom is not None and obs:                     # s134d：轉動中的門扇被追蹤器當成移動障礙（速度≈門扇末端 0.1 m/s、中心落後 >0.06 m）⇒ CBF 把底盤推離共轉、閉鏈偏差 8.26 mm 停；共轉中門扇帶 0.15 m 內（沿門扇 −0.05～w＋0.10）的動態障礙不進 CBF（門扇碰撞由門專屬淨空負責）
                dd_ = self.door_geom; h_ = np.asarray(dd_['hinge'], float)[:2]; u_ = np.asarray(dd_['dir'], float)[:2]; u_ = u_ / max(float(np.linalg.norm(u_)), 1e-9)
                c_, s_ = math.cos(-float(self.phi_now)), math.sin(-float(self.phi_now))
                ue_ = np.array([c_ * u_[0] - s_ * u_[1], s_ * u_[0] + c_ * u_[1]]); un_ = np.array([-ue_[1], ue_[0]])
                w_leaf_ = -(self._phi_ref(t_eff + DT) - self._phi_ref(t_eff - DT)) / (2.0 * DT)   # 門扇角速度（世界 z 向，rad/s）
                keep_ = []
                for o_ in obs:
                    p_ = np.array([float(o_['x']), float(o_['y'])]) - h_
                    if abs(float(p_ @ un_)) <= 0.15 and -0.05 <= float(p_ @ ue_) <= float(dd_['w']) + 0.10:
                        continue
                    if self._leaf_like(o_, p_, ue_, un_, w_leaf_, float(dd_['w'])):
                        continue
                    keep_.append(o_)
                obs = keep_
                nr_ = [o_ for o_ in keep_ if math.hypot(float(o_['x']) - q[0], float(o_['y']) - q[1]) < float(o_['radius']) + 0.9]
                if nr_ and self.t - getattr(self, '_t_obs_ev', -9.0) > 0.25:   # 12/30 只記錄：關門時底盤旁還有會動的障礙物（查「底盤被突然煞住」用）
                    self._t_obs_ev = self.t; self._ev('swing_obs', phi_deg=round(math.degrees(float(self.phi_now)), 1), near=[[round(float(o_[k_]), 2) for k_ in ('x', 'y', 'radius', 'vx', 'vy')] for o_ in nr_[:4]])
        else:                                                         # CONFIRM、BIND、UNBIND、FINGERS、RETREAT：底盤錨定
            X = [XO.from_xytheta(*self.b_anchor)] * (XO.N + 1)
            xi = [np.zeros(3)] * (XO.N + 1)
            umin0, src = float('nan'), 'anchor'
            if self.phase == 'RETREAT':
                u_ = lambda tt: XE.minjerk(min(max((tt - self.t_ph0) / P.T_RET, 0.0), 1.0))[0]   # noqa: E731
                Ts = []
                for k in range(XO.N + 1):
                    T_ = self.T_rel_r0.copy(); T_[:3, 3] = T_[:3, 3] + u_(t_eff + k * DT) * self.dvec_b; Ts.append(T_)
            else:
                Tw = K.fk(q, 'link_tcp') if self.T_rel_s is None else _T3(self.b_anchor) @ self.T_rel_s
                Ts = [np.linalg.inv(_T3(self.b_anchor)) @ (self.T_grasp if self.phase in ('CONFIRM', 'BIND') else Tw)] * (XO.N + 1)
        arm = dict(mode='active', K=K, tcp='link_tcp', q_arm=qp[3:], s_arm=sp, u_arm_prev=self.u_prev[3:], model=self.cfg.arm_model, T_seq=np.array(Ts), w_p=w_p,
                   lo=XO.LITE6_SAFE.lower, hi=XO.LITE6_SAFE.upper, tcp_rel_base=tcp_rel, qp_solver='gi', **B.W_ARM)
        if q_post is not None:
            arm.update(q_post=q_post, w_q=5.0)
        mpc = self.mpc
        u_min_saved = np.asarray(mpc.cfg.u_min, float).copy()
        u_max_saved = np.asarray(mpc.cfg.u_max, float).copy()
        if math.isfinite(umin0):
            mpc.cfg.u_min = np.array([umin0, u_min_saved[1], u_min_saved[2]])
        import time
        w0 = time.perf_counter()
        P.park_cap_apply(mpc, self._park_cap())
        try:
            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
        self.wg_log.append((round(self.t, 3), 'door_close:' + self.phase, round((time.perf_counter() - w0) * 1e3, 2), str(r.status), src, len(obs), int(r.cbf_active), PK._obs_near(obs, qp), [round(float(X[0][0, 2] - qp[0]), 4), round(float(X[0][1, 2] - qp[1]), 4), round(float(math.atan2(X[0][1, 0], X[0][0, 0]) - qp[2] + math.pi) % (2 * math.pi) - math.pi, 4)]))   # 底盤參考誤差（x, y, 偏航）
        if not np.isfinite(np.asarray(r.u_opt, float)).all():
            return None, 'wgmpc_nonfinite'
        return P.wg_result(self, r, src)
