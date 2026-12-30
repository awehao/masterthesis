#!/usr/bin/env python3
"""穿門後：開抽屜→取筆→返回（Howard 11/18「從開門銜接開抽屜」、選定「開門→開抽屜→取筆→返回」；Claude 自行裁定，Codex 用量用完期間）。
同一個 gmpc_wb 實例（承接穿門控制器：mpc、設定點、在途管線、前一筆命令、導航前端輸入；不重設、不清管線、任務切換不強制停車）。
停止尾段、候選核對、步進骨架沿用 DoorPassCtrl／TablePickCtrl（每拍候選＋同一停法到停穩的全身淨空核對；淨空模型含抽屜方盒，開度＝本控制器的量測估計）。
任務段（self.task）與階段：
  handle   APPROACH → CLOSE → CONFIRM（同取物：兩指接觸力＋未全閉，連續 0.3 s）⇒ dr_attach（執行端 FixedJoint 夾爪↔抽屜，理想抓持，同門把）
           PULL     底盤參考與 TCP 參考同沿拉出方向平移 OPEN_M（最小急動 T_PULL；全身拉開）；開度估計＝TCP 沿拉出方向位移（運動學，非真值）。
                    完成＝名目時間到且 TCP 對參考 ≤ 5 mm ⇒ dr_release（附開度估計）。
           UNBIND   命令零，等執行端解除 FixedJoint 的回報（dr_unbound）。
           FINGERS  手指張開，兩指實測 ≥ 8.5 mm。
           RETREAT  TCP 沿接近軸反向退 S_RET、並在 35% 名目時間後開始抬高 RET_LIFT（越過面板頂；底盤錨定）⇒ 事件 pick_dr_released（開度）⇒ WAIT（保持）等監督送觀察封包。
  observe  APPROACH（目標＝俯視觀察位姿、底盤收斂到觀察底盤位）→ OBSERVE（保持；事件 pick_dr_observing）等監督送夾筆封包。
  marker   同 TablePickCtrl：APPROACH → CLOSE → CONFIRM（⇒ attach，執行端 FixedJoint 夾爪↔筆）→ LIFT → VERIFY（⇒ pick_lifted）→ CARRY → RETURN。
不宣稱：把手位置用場景登錄（已知家具）＋理想里程，不是視覺；抓持（把手、筆）在夾住證據成立後為理想連接；淨空模型不含筆本體。"""
import math
import os

import numpy as np

import door_pick_ctrl as PK
import door_pass_ctrl as P
import drawer_scene as D

G, XO, XE, K, B, C0, S, W = P.G, P.XO, P.XE, P.K, P.B, P.C0, P.S, P.W
NPH, PHYS, DT, D_STEPS = P.NPH, P.PHYS, P.DT, P.D_STEPS
_T3, _log_R, _exp_R = P._T3, P._log_R, P._exp_R
D.install(W)
T_PULL = float(os.environ.get('DR_T_PULL', '4.0'))
PULL_TOL = 0.005
WAIT_TO_S = float(os.environ.get('DR_WAIT_TO_S', '20.0'))             # 等監督封包（選位在監督背景執行緒）
OBS_TOL_M, OBS_TOL_DEG = 0.010, 5.0
RET_LIFT = float(os.environ.get('DR_RET_LIFT', '0.18'))              # 放手退出時另抬高（越過抽屜面板頂再去俯視；s39 直接混接 ⇒ 手指掃到面板被停）
T_RET_DR = float(os.environ.get('DR_T_RET', '2.5'))
H_FQ, H_FQ_TOL, H_FSUM = 0.0018, 0.0006, 1.0                         # 把手夾持證據：兩指開度在 26 mm 橫桿接觸開度 1.8 mm ±0.6 mm、兩指合力 ≥1.0 N（第二十趟 Isaac：開度 1.74/1.75 mm 但力 4.8／0.22 N 不對稱 ⇒ 原「兩指各 ≥0.5 N」判逾時）
H_FQ_TOL = float(os.environ.get('DR_H_FQ_TOL', '0.0008'))            # 11/25：實際夾橫桿開度 1.2–1.45 mm（139／142／145／150），原 ±0.6 mm 下限 1.2 mm 貼邊 ⇒ 第 150 趟拉開中 1.17 mm 判脫手；夾空時兩指閉到 ≈0，下限 1.0 mm 仍可分辨
LOST_TICKS = int(os.environ.get('DR_LOST_TICKS', '3'))                 # 拉開中連續幾拍不符才判脫手（單拍跳動不停）
Q_UNFOLD = np.array([float(x) for x in os.environ.get('DR_Q_UNFOLD', '-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018').split(',')])   # 抓把手前展開到原收臂構型（第二十三趟：緊湊收臂直接接近 ⇒ 自身淨空 4.9 mm）
UNFOLD_TOL = 0.03
CLOSE_UNF_ANCHOR = os.environ.get('DR_CLOSE_UNF_ANCHOR', '1') == '1'
REGRASP_HOLD = os.environ.get('DR_REGRASP_HOLD', '1') == '1'
CLOSE_UNF_V = float(os.environ.get('DR_CLOSE_UNF_V', '0.15'))        # 關抽屜展開段退到關抽屜站位的參考速度（m/s）
REGRASP_MAX = int(os.environ.get('DR_REGRASP_MAX', '2'))
BIN_DIRECT_QD = float(os.environ.get('DR_BIN_DIRECT_QD', '1.0'))      # 上面那段展開的關節峰速（rad/s）
BIN_DIRECT = os.environ.get('DR_BIN_DIRECT', '0') == '1'             # 12/25 夜（Howard 11/19「不停車動手臂」）：筆入盒後不先收臂，手臂從收納盒直接展開去關抽屜（原：車停 5 s 收臂、再重新展開 4 s）；預設關
VIS_LATE = os.environ.get('DR_VIS_LATE', '1') == '1'                 # 11/25 第 171 趟：關抽屜視覺開度晚到（抓取線已開始、閉爪中 0.2 s）被略過 ⇒ 抽屜被推入 10 mm 夾空；重夾沿工具軸加深追不到 ⇒ 晚到也採用：沿拉出方向平移目標，閉爪／確認中則張開重夾（不另加深）
VIS_REDO_MIN_S = float(os.environ.get('DR_VIS_REDO_MIN_S', '1.2'))   # 晚到視覺重夾：張開後至少等此秒數（手臂移到新目標）才閉爪
REGRASP_DZ = float(os.environ.get('DR_REGRASP_DZ', '0.006'))           # 每次重夾沿工具軸再深（m）；第 110 趟：第一次夾空時手指把抽屜推進 12.6 mm，2 mm 步長兩次重試追不上 ⇒ 6 mm
REGRASP_DZ_OPEN = float(os.environ.get('DR_REGRASP_DZ_OPEN', '0.002'))   # 開抽屜（第一次抓把手）重夾每次再深：11/25 第 146、148 趟開抽屜重夾用 6 mm ⇒ 橫桿卡進手指根部、放手後退不出來、抬升時下指頂橫桿 42–49 N 鎖存；6 mm 是為關抽屜（抽屜被推動）設的，開抽屜回到原 2 mm
REGRASP_DEEP = float(os.environ.get('DR_REGRASP_DEEP', '0.004'))       # 關抽屜再夾：沿工具軸預先再深（m）。放手退開會使抽屜漂移（第 105 趟拖出 7.3 mm 仍夾到、第 110 趟推進 3.1 mm ⇒ 淺 3 mm 夾空）；
                                                                      #   抽屜半開可滑動，夾深只會把抽屜往關的方向推（不像第一次抓時抽屜頂住限位會卡指根）⇒ 偏深是安全側
OBS_QD = float(os.environ.get('DR_OBS_QD', '0.6'))                    # 俯視關節空間移動峰速上限（rad/s）
UNF_QD = float(os.environ.get('DR_UNF_QD', '1.2'))                    # 展開關節空間峰速（rad/s）：Howard「依照硬體限制」，Lite 6 手冊 180°/s＝3.14 rad/s，取 38%（原沿用俯視 0.6 ⇒ 展開 7.25 s，照導航接近時底盤已到站等手臂）
W_Q_OBS = float(os.environ.get('DR_W_Q_OBS', '5.0'))
W_Q_APP = float(os.environ.get('DR_W_Q_APP', '0.0'))                  # 把手接近的關節姿態引導權重（s52：1.0 時引導解與實際底盤位不符 ⇒ 接近誤差 110 mm 未到位；預設關）
OBS_BUMP = float(os.environ.get('DR_OBS_BUMP', '0.05'))              # 俯視接近路徑上拱（m）
CARRY_POS = np.array([float(x) for x in os.environ.get('DR_CARRY_POS', '0.30,0.0,0.70').split(',')])   # 持筆收臂位（底盤座標）：原收臂點 (0.36, 0, 0.588) 在拉開的抽屜正上方、低於面板頂 0.60 ⇒ 返回後退會撞面板；改高 0.70（離線 σ 0.117）
T_CARRY_DR = float(os.environ.get('DR_T_CARRY', '4.0'))
CLOSE_LEAVE_M = float(os.environ.get('DR_CLOSE_LEAVE_M', '0.005'))
LIFT_DELAY = 0.35                                                     # 抬升自退出名目時間的 35% 起（先水平離開橫桿）
RET_LIFT_DEPTH_K = float(os.environ.get('DR_RET_LIFT_DEPTH_K', '1.0'))   # 重夾加深量對抬升起點的補償倍率（0＝原固定 35%）
RET_CLEAR = float(os.environ.get('DR_RET_CLEAR', '0'))                # 放手退出：實測沿退出方向退滿此距離才開始抬（0＝原依時間抬）；11/25 第 152–154 趟：低位伸手夾橫桿時手臂不先抬就幾乎退不動（3.65 s 只退 1.2–10 mm），閘門反而逾時 ⇒ 預設關，靠開抽屜重夾只再深 2 mm 避免卡桿
RET_CENTER = os.environ.get('DR_RET_CENTER', '1') == '1'
RET_CENTER_MAX = float(os.environ.get('DR_RET_CENTER_MAX', '0.008'))
HJ = os.environ.get('DR_JBLEND', '0') == '1'                          # 12/25 抓抽屜把手的伸手（預設關）：原本手的目標一開始就混向世界固定的把手，底盤還在 0.5–0.85 m 外、手臂搆不到 ⇒ 肘關節頂速 2.3 s、
                                                                      #   車頭被帶過頭 5–10° 再轉回、底盤一進伸手段由 0.26 突降到 ~0.1 m/s 再爬 5 s。1＝手臂在底盤座標以關節內插先擺好抓取構型（同茶几圓柱的作法），
                                                                      #   底盤等減速把手帶到把手前，離站位 HJ_D[0]→HJ_D[1] 之間才平順換成世界固定的預抓點
HJ_QD = (float(os.environ.get('DR_JB_QD', '0.65')), float(os.environ.get('DR_JB_QD_MAX', '1.0')))   # 關節峰速：舒適／上限（rad/s）；實際時長配合底盤到站時間
HJ_D = (float(os.environ.get('DR_JB_D0', '0.38')), float(os.environ.get('DR_JB_D1', '0.18')))
HJ_TG = 1.2                                                           # 換到世界目標的進度 0→1 至少這麼久（s）
HJ_A, HJ_DS = float(os.environ.get('DR_FLOW_A', '0.10')), float(os.environ.get('DR_FLOW_DS', '0.18'))   # 底盤等減速（m/s²）、減到抓取線速時離站位的距離（m）
AIM_KEEP = os.environ.get('DR_AIM_KEEP', '0') == '1'                  # 12/25：抓把手接近段收斂的下垂補償 aim_off 原本只用到 CONFIRM；拉開／解綁／張指／退開丟掉 ⇒ 手下沉（替身起拉掉 2.5–5 mm；Isaac 張指後下沉 7.4 mm，
                                                                      #   橫桿卡在手指上，144 趟中 45 趟抬手時把抽屜推回 >8 mm；下沉 <7 mm 的 76 趟 0 次）⇒ 1＝沿用到退開，抬起時隨抬升淡出。預設關


PUSH = os.environ.get('DR_PUSH_CLOSE', '0') == '1'                    # 12/26 晚（預設關）：筆抬起後不先放盒、不再抓把手，直接用夾爪外殼把抽屜推回去；放筆入盒與收臂改成車開走之後邊走邊做（drawer_push.py）
PUSH_NOLIFT = PUSH and os.environ.get('DR_PUSH_NOLIFT', '0') == '1'    # 12/26 晚（預設關）：同 drawer_push.NOLIFT
PUSH_LEAD = float(os.environ.get('DR_PUSH_LEAD', '0.8'))              # 推完前這麼多秒先請監督送下一個導航目標（規劃要時間；推的時候底盤不吃導航）
PUSH_DONE = float(os.environ.get('DR_PUSH_DONE', '0.006'))            # 離推的終點這麼近就算推完（尾端減速很慢，不等）
PUSH_TO_S = 3.0
PUSH_NOSTATIC = os.environ.get('DR_PUSH_NOSTATIC', '0') == '1'        # 12/30（預設關）：快推完時導航目標換成下一站 ⇒ 櫃子不再因為「離目標近」被略過，底盤一拍內被避障推開 5–15 cm/s、手撞上關好的抽屜（1353、1380：85–108 N）
PUSH_UP, PUSH_BACK, PUSH_VIA = 0.14, 0.06, 0.4                        # 推完轉去放盒：先抬高 0.14、退開 0.06 m，抬到 40 % 時間就開始轉（兩段最小急動疊加；離線底盤不動 env ≥ 16 mm）
PUSH_UP_QD = 0.9
PUSH_UP_T = float(os.environ.get('DR_PUSH_UP_T', '0.8'))              # 抬高退開那一下至少這麼多秒（0.8 s 的急動占整趟手臂急動約三成；車已經在開，慢一點不多花時間）
PUSH_BIN_QD = float(os.environ.get('DR_PUSH_BIN_QD', '0'))            # 轉去放盒的關節峰速（rad/s；0＝同 PK.BIN_QD）


class DrawerCtrl(PK.TablePickCtrl):
    def __init__(self, src, t0, app):
        """app（odom）：T_grasp＝把手抓取 TCP（已含越過桿心量）、base_goal、T、T_b、t_l0、pull（拉出方向 x,y）、open_m。"""
        super().__init__(src, t0, app)
        self.T_grasp = np.asarray(app['T_grasp'], float).copy()      # 把手：不再加圓柱的 GRASP_DEPTH（越過桿心量已在資產 tcp_offset_along_tool_z）
        self.task = 'handle'
        self.app_tol_z = None                                         # 把手、筆：深度方向影響夾取 ⇒ 維持 5 mm 球
        self.app_tol_fy = float(os.environ.get('DR_APP_TOL_FY', '0.0008'))   # 把手開合軸誤差門檻（筆另設：見 next_app）
        self.app_v = None                                             # 接近速度框只用在圓柱
        self.pull = np.r_[np.asarray(app['pull'], float)[:2], 0.0]
        self.pull = self.pull / max(float(np.linalg.norm(self.pull)), 1e-9)
        self.open_m = float(app.get('open_m', 0.20))
        self.T_pull = float(app.get('T_pull', T_PULL))
        self.dr_attach, self.dr_release, self.dr_unbound, self.q_open = False, False, False, 0.0
        self.T_p0, self.b_p0, self.T_hold, self.T_rel_r0, self.dvec_b, self.T_obs0 = None, None, None, None, None, None
        self.q_obs, self.q_obs0, self.q_arm_now = None, None, None
        D.set_open(0.0)
        if app.get('drawer_pose') is not None:                       # 視覺估計的抽屜位姿（監督融合把手偵測）⇒ 淨空模型與把手幾何依此
            D.set_pose(*[float(x) for x in app['drawer_pose']])
            self._ev('pick_dr_pose_vision', pose=[round(float(x), 4) for x in app['drawer_pose']])
        self.flow = app.get('flow')                                   # Howard 11/21 晚：把手也照導航移動中抓（底盤參考＝導航前端；把手附近只改偏航與限速；閉爪看狀態；不畫經過線）
        self._flow_w = 0.0
        self.q_unf0 = None
        if os.environ.get('PASS_Q_STOW') and float(np.abs(np.asarray(src.s, float) - Q_UNFOLD).max()) > UNFOLD_TOL and app.get('motm') is None:   # 緊湊收臂導航 ⇒ 先關節空間展開（移動中抓取不展開：接近段直接姿態引導，展開與底盤移動重疊）
            self.phase, self.T_unf = 'UNFOLD', None
            self._ev('pick_phase', phase='UNFOLD')
        self.q_h = np.asarray(app['q_grasp'], float).copy() if app.get('q_grasp') is not None else None   # 把手抓取關節解（選位時算；s51 底盤偏航差 0.47 rad 時手腕走 j5 −1.76 ⇒ 自身淨空 4.6 mm）
        self.q_h0 = None
        if self.q_h is not None and W_Q_APP > 0.0:
            self.app_w_q = W_Q_APP
            self.app_qpost = self._handle_qpost
        self._hj, self._hj_on = None, bool(HJ and self.flow and self.q_h is not None and app.get('motm') is None)
        if self._hj_on:
            self.flow = dict(self.flow, v_line=0.06)                  # 抓取線速度照原本 0.06（_tls 只在有 _jqg 時讀 v_line）
        self._ev('pick_dr_start', T_grasp=[round(float(x), 4) for x in self.T_grasp[:3, 3]], pull=[round(float(x), 4) for x in self.pull[:2]], open_m=self.open_m)

    RT_KIND = 'drawer'                                                # 邊走邊更新：把手

    def _rt_ok(self):
        return self.task == 'handle' and not getattr(self, 'close_mode', False) and self.phase in ('UNFOLD', 'APPROACH')

    def _rt_moved(self):
        """抽屜的淨空模型跟著平移（每差 2 mm 更新一次；模型重建有成本）。"""
        l_ = getattr(self, '_rt_pose', None)
        if l_ is None:
            l_ = self._rt_pose = (float(D.POSE[0]), float(D.POSE[1]), float(D.YAW), np.zeros(2))
        if float(np.hypot(*(self._rt_d - l_[3]))) >= 0.002:
            self._rt_pose = (l_[0], l_[1], l_[2], self._rt_d.copy()); D.set_pose(l_[0] + float(self._rt_d[0]), l_[1] + float(self._rt_d[1]), l_[2])

    def _bg_window(self, qp, v_max=None):
        """底盤參考：自預測起點直線減速收斂到 app_prof base_goal（同 nav_window 到點後分支；偏航差取模、限 0.3 rad/s）。"""
        bg = np.asarray(self.app_prof['base_goal'], float); X, xi = [], []
        p = np.asarray(qp[:3], float).copy()
        for k in range(XO.N + 1):
            d_ = bg[:2] - p[:2]; dist = float(np.linalg.norm(d_)); dth = (bg[2] - p[2] + math.pi) % (2 * math.pi) - math.pi
            v = min(G.BG_V if v_max is None else v_max, 0.8 * dist / 0.5)
            w = max(-0.3, min(0.3, dth / 0.5))
            X.append(XO.from_xytheta(float(p[0]), float(p[1]), float(p[2])))
            vw_ = (v * d_ / dist) if dist > 1e-6 else np.zeros(2)
            c_, s_ = math.cos(p[2]), math.sin(p[2])
            xi.append(np.array([c_ * vw_[0] + s_ * vw_[1], -s_ * vw_[0] + c_ * vw_[1], w]))
            p = p + DT * np.array([vw_[0], vw_[1], w])
        return X, xi

    # ---- 監督送的下一段封包（observe／marker）
    def next_app(self, app, t0):
        kind = app.get('kind')
        if kind == 'dr_push':                                        # 推抽屜的底盤終點與時長（監督在夾筆時背景算好；沒收到就照原流程：放盒 → 再抓把手）
            ok_ = PUSH and self.task == 'marker' and self.phase in ('APPROACH', 'CLOSE', 'CONFIRM', 'LIFT', 'VERIFY')
            if ok_:
                self.push = dict(app['plan'])
            self._ev('pick_push_plan' if ok_ else 'pick_push_ignored', phase=self.phase, plan={k_: app['plan'].get(k_) for k_ in ('To', 'Tp', 'side', 'back', 'dyaw', 'env', 'self', 'qd')})
            return
        if kind == 'dr_close_vis':                                   # 11/24：關抽屜重抓前的視覺開度更新（展開／接近段、抓取線開始前才採用；不重設其他狀態）
            if getattr(self, 'close_mode', False) and self.task == 'handle' and self.phase in ('RETURN', 'UNFOLD', 'APPROACH') and getattr(self, '_t_line0', None) is None and not getattr(self, '_vis_applied', False):
                pv_ = np.r_[np.asarray(app['pull'], float)[:2], 0.0]; pv_ = pv_ / max(float(np.linalg.norm(pv_)), 1e-9)
                dq_ = float(app['q_vis']) - float(app['q_open'])
                self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + dq_ * pv_
                self.open0 = float(app['q_vis']); self.open_m = max(0.0, self.open0 - CLOSE_LEAVE_M)
                self._vis_applied = True
                self._ev('pick_dr_regrasp_vis', dq_mm=round(dq_ * 1e3, 2), q_vis=round(float(app['q_vis']), 4), phase=self.phase)
            elif VIS_LATE and getattr(self, 'close_mode', False) and self.task == 'handle' and self.phase in ('APPROACH', 'CLOSE', 'CONFIRM') and not getattr(self, '_vis_applied', False) and not self.dr_attach:
                pv_ = np.r_[np.asarray(app['pull'], float)[:2], 0.0]; pv_ = pv_ / max(float(np.linalg.norm(pv_)), 1e-9)
                dq_ = float(app['q_vis']) - float(app['q_open'])
                self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + dq_ * pv_
                self.open0 = float(app['q_vis']); self.open_m = max(0.0, self.open0 - CLOSE_LEAVE_M)
                self._vis_applied = True
                redo_ = self.phase in ('CLOSE', 'CONFIRM')
                self._ev('pick_dr_regrasp_vis_late', dq_mm=round(dq_ * 1e3, 2), q_vis=round(float(app['q_vis']), 4), phase=self.phase, redo=redo_)
                if redo_:                                              # 閉爪／確認中：張開、手臂移到新目標後重閉（不計入重夾次數、不另加深）
                    self.finger_cmd, self._reopen_t, self.n_ev, self._vis_redo = P.FINGER_OPEN, self.t, 0, True
                    if self.phase == 'CLOSE':
                        self._goto('CONFIRM', vis_redo=True)
            else:
                self._ev('pick_dr_vis_ignored', phase=self.phase, task=self.task, line=getattr(self, '_t_line0', None) is not None)
            return
        self.aim_off = np.zeros(3)                                    # 瞄準補償換段歸零（新目標重新收斂）
        self.app_qpost = None                                         # 把手接近的姿態引導只用在把手段
        self._hj, self._hj_on, self._jq0, self._jqg = None, False, None, None   # DR_JBLEND 只用在第一次抓把手
        if kind == 'observe' and self.task == 'handle' and self.phase == 'WAIT':
            self.task = 'observe'
            self.T_grasp = np.asarray(app['T_obs'], float).copy()
            self.T_obs0 = None if self.T_hold is None else self.T_hold.copy()   # 起點＝退出終點（世界）
            self.q_obs = np.asarray(app['q_obs'], float).copy() if app.get('q_obs') is not None else None   # 俯視構型（關節空間過去；s42）
            self.q_obs0 = None
        elif kind == 'dr_close' and self.task == 'marker' and (self.phase == 'RETURN' or (BIN_DIRECT and self.phase == 'BIN_STOW')) and getattr(self, 'binned', False):   # Howard 11/19「抽屜也要關阿」：取筆放盒收臂後夾回把手、全身推回（拉開的反向）
            self.task, self.close_mode = 'handle', True
            self.d_line = PK.D_LINE                                       # 取筆可能用 0.12 預抓；關抽屜再夾橫桿回到 0.08
            self.app_tol_fy = float(os.environ.get('DR_APP_TOL_FY', '0.0008'))   # 關抽屜再夾同一橫桿：恢復開合軸門檻
            self.open0 = float(app.get('q_open', self.q_open))
            self.pull = -np.r_[np.asarray(app['pull'], float)[:2], 0.0]
            self.pull = self.pull / max(float(np.linalg.norm(self.pull)), 1e-9)
            self.open_m = max(0.0, self.open0 - CLOSE_LEAVE_M)              # 留 5 mm 不撞關閉限位（理想連接下硬推限位會拉扯手臂）
            self.T_grasp = np.asarray(app['T_grasp'], float).copy()
            Tb_ = getattr(self, 'T_bar_hold', None)
            if REGRASP_HOLD and Tb_ is not None and float(np.linalg.norm(Tb_[:3, 3] - self.T_grasp[:3, 3])) <= 0.02:   # Isaac 103：選位抓取位＋估計開度（0.2003，真值 0.1989）⇒ 深度淺 1.9 mm、側向差 2.2 mm ⇒ 夾空；改用拉開終點實際握桿 TCP（重現第一次抓的相對位姿）
                pu_ = np.r_[np.asarray(app['pull'], float)[:2], 0.0]; pu_ = pu_ / max(float(np.linalg.norm(pu_)), 1e-9)
                dd_ = float(np.dot(Tb_[:3, 3] - self.T_grasp[:3, 3], pu_))   # 只取沿拉出（＝接近深度）軸的差：深度重現第一次抓（第 103 趟成敗差在深度 3.1 vs 1.3 mm），側向／高度仍用名目中心（替身 s217d：整個位姿照搬 ⇒ 側向偏移帶過去、超出 6 mm）
                self._ev('pick_dr_regrasp_hold', d_mm=round(float(np.linalg.norm(Tb_[:3, 3] - self.T_grasp[:3, 3])) * 1e3, 2), d_pull_mm=round(dd_ * 1e3, 2))
                self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + dd_ * pu_
            if app.get('q_vis') is not None:                           # 11/24：視覺量到的實際開度（放手退開後抽屜漂移）⇒ 目標沿拉出方向平移（第一次抓的相對深度照舊）
                pv_ = np.r_[np.asarray(app['pull'], float)[:2], 0.0]; pv_ = pv_ / max(float(np.linalg.norm(pv_)), 1e-9)
                dq_ = float(app['q_vis']) - float(app.get('q_open', self.open0))
                self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + dq_ * pv_
                self.open0 = float(app['q_vis']); self.open_m = max(0.0, self.open0 - CLOSE_LEAVE_M)
                self._ev('pick_dr_regrasp_vis', dq_mm=round(dq_ * 1e3, 2), q_vis=round(float(app['q_vis']), 4))
            if REGRASP_DEEP > 0.0:
                self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + REGRASP_DEEP * self.T_grasp[:3, 2]
                self._ev('pick_dr_regrasp_deep', mm=round(REGRASP_DEEP * 1e3, 1))
            self.dr_attach, self.dr_release, self.dr_unbound = False, False, False
            self.T_p0, self.b_p0, self.T_rel_r0, self.dvec_b, self.n_ev, self.T_hold = None, None, None, None, 0, None   # T_hold 必清（s80：確認段保持舊退出位姿 ⇒ 手臂抬走、證據逾時）
            self.finger_cmd = P.FINGER_OPEN
            self._unf_qd = min(UNF_QD, BIN_DIRECT_QD) if self.phase == 'BIN_STOW' else UNF_QD   # 從收納盒直接展開：第一軸要轉 2.7 rad，照關節限速 1.0 rad/s 排時程（1.2 會被夾平、各軸不同步）
            self.q_unf0, self.b_unf, self.regrasp_n, self._reopen_t = None, None, 0, None
            self._vis_applied = app.get('q_vis') is not None
            self._vis_redo = False
            self.app_prof = dict(base_goal=list(app['base_goal']), door=None)
            self.T_app, self.T_b, self.t_l0 = float(app['T']), float(app['T_b']), float(app['t_l0'])
            self._bg, self._t_arr, self._t_line0, self._bp = np.asarray(app['base_goal'], float)[:2].copy(), None, None, 0.0   # 關抽屜把手也走狀態閘門
            self.T_rel0 = None
            self.t = float(t0)
            self.motm, self.m_s0, self.m_t0 = None, None, None          # s90d：把手移動中路線參考不可帶進後續段
            self._soft_t0 = None                                      # PICK_SOFT_T：第二次接近也重新漸增
            self.flow, self._flow_w = app.get('flow'), 0.0               # 關抽屜再夾把手：同樣照導航移動中抓
            self._goto('UNFOLD', task='close', open0=round(self.open0, 4))
            return
        elif kind == 'marker' and self.task == 'observe' and self.phase == 'OBSERVE':
            self.task = 'marker'
            self.bin_carry_first = True
            self.app_tol_fy = None                                    # 筆可被推正（非固定橫桿）：不另設開合軸門檻                               # 收納盒：筆先兩段式收臂再放盒
            self.T_grasp = np.asarray(app['T_grasp'], float).copy()   # 已含越過筆軸 4 mm（drawer_reach.grasp_T；s44 這裡再加一次 ⇒ TCP 在筆軸下 9.5 mm，替身判未夾到）
            self.d_line = float(app.get('d_line', PK.D_LINE))           # 預抓高度＝選位用的高度（Isaac 98：0.08 不可行時改 0.12）
        else:
            self._ev('pick_dr_app_ignored', kind=kind, task=self.task, phase=self.phase)
            return
        self.flow = None                                              # 觀察位／夾筆：不照導航（底盤收斂到選位）
        self.motm, self.m_s0, self.m_t0 = None, None, None              # s90d：把手 MotM 路線參考（s 隨時間增長）殘留到夾筆接近 ⇒ 底盤 0.26 m/s 往 +y 衝、link4 擦櫃側板
        self.app_prof = dict(base_goal=list(app['base_goal']), door=None)
        self.T_app, self.T_b, self.t_l0 = float(app['T']), float(app['T_b']), float(app['t_l0'])
        if kind == 'observe' and self.q_obs is not None and self.q_arm_now is not None:   # 關節空間時長：最大關節位移 ÷ OBS_QD（最小急動峰速 1.875×）
            self.T_app = max(self.T_app, 1.875 * float(np.abs(self.q_obs - self.q_arm_now).max()) / OBS_QD + PK.T_SETTLE)
        self.T_rel0 = None
        self.t = float(t0)
        self._goto('APPROACH', task=self.task, base_goal=[round(float(x), 4) for x in app['base_goal']], T=round(self.T_app, 3))

    def _obs_q(self, t_abs):
        u = XE.minjerk(min(max((self._pt(t_abs) - self.t_ph0) / max(self.T_app - PK.T_SETTLE, 1e-6), 0.0), 1.0))[0]
        return (1.0 - u) * self.q_obs0 + u * self.q_obs

    def _obs_rel(self, t_abs):
        return K.fk(np.r_[np.zeros(3), self._obs_q(t_abs)], 'link_tcp')    # 相對底盤（關節直線插值的正向運動學）

    def _app_target(self, t_abs, Xk):
        if self.task == 'handle' and self.phase == 'APPROACH' and getattr(self, '_hj', None) is not None:
            return self._hj_target(t_abs, Xk)
        if self.task != 'observe':
            return super()._app_target(t_abs, Xk)
        if self.T_obs0 is None:
            return self.T_grasp
        u = XE.minjerk(min(max((self._pt(t_abs) - self.t_ph0) / max(self.T_app - PK.T_SETTLE, 1e-6), 0.0), 1.0))[0]   # 世界座標：退出終點 → 俯視位（不掛在移動底盤上；s40 掛底盤 ⇒ 底盤前進把夾爪帶向面板）
        A, Bm = self.T_obs0, self.T_grasp
        T = np.eye(4)
        T[:3, 3] = (1 - u) * A[:3, 3] + u * Bm[:3, 3] + OBS_BUMP * math.sin(math.pi * u) * np.array([0.0, 0.0, 1.0])
        T[:3, :3] = A[:3, :3] @ _exp_R(u * _log_R(A[:3, :3].T @ Bm[:3, :3]))
        return T

    def _carry_target(self, t_abs):
        if self.task != 'marker':
            return super()._carry_target(t_abs)
        r = min(max((t_abs - self.t_ph0) / T_CARRY_DR, 0.0), 1.0)
        uz = XE.minjerk(min(r / 0.6, 1.0))[0]
        ux = XE.minjerk(min(max((r - 0.4) / 0.6, 0.0), 1.0))[0]         # 先抬高、後水平（s47 直線斜移 ⇒ link_eef 擦面板頂 5.0 mm 被停）
        A = self.T_rel_s0
        T = np.eye(4)
        T[:2, 3] = (1 - ux) * A[:2, 3] + ux * CARRY_POS[:2]
        T[2, 3] = (1 - uz) * A[2, 3] + uz * CARRY_POS[2]                # 只移位置（同圓柱）；姿態保持朝下
        T[:3, :3] = A[:3, :3]
        return T

    def _T_line(self, s_):
        if self.task == 'observe':
            return self.T_grasp.copy()                                # 觀察位：不走抓取線
        return super()._T_line(s_)

    def _unf_q(self, t_abs):
        u = XE.minjerk(min(max((self._pt(t_abs) - self.t_ph0) / max(self.T_unf, 1e-6), 0.0), 1.0))[0]
        return (1.0 - u) * self.q_unf0 + u * Q_UNFOLD

    # ---- DR_JBLEND：伸手＝底盤座標關節內插＋底盤等減速帶進去
    def _hj_v(self, d):
        vc = float(self.flow.get('v_cap', 0.06))
        return min(math.sqrt(vc * vc + 2.0 * HJ_A * max(float(d) - HJ_DS, 0.0)), max(PK.FLOW_V_HI, vc))

    def _jb_wq(self):
        hj = getattr(self, '_hj', None)
        return super()._jb_wq() if hj is None else max(PK.JB_WQ * (1.0 - XE.minjerk(hj['g'])[0]), 0.02)   # 換到世界固定的預抓點後手臂要多伸一點，不再拉回選位構型

    def _pred(self, q):
        qp, sp = super()._pred(q)
        self._qp_last = qp
        return qp, sp

    def _hj_yaw(self, qp, X):
        """展開中就開始轉向抓取朝向（同接近段的距離權重，接近段接著用同一個起點）：轉車頭攤在 1.3→0.4 m，不擠在伸手起步那 1 s（原：轉太快 ⇒ 參考被時間縮放，車速 0.26→0.14 再回來）。"""
        rt_, ri_ = float(self.flow.get('r_turn', 1.3)), float(self.flow.get('r_in', 0.4)); b0 = np.asarray(self.flow['b0'], float)
        if getattr(self, '_yaw_lock', None) is None:
            if math.hypot(float(qp[0]) - b0[0], float(qp[1]) - b0[1]) >= rt_:
                return X
            self._yaw_lock = float(qp[2])
            self._ev('pick_yaw_lock', yaw=round(self._yaw_lock, 3), at='unfold')
        dy = (float(b0[2]) - self._yaw_lock + math.pi) % (2 * math.pi) - math.pi; out = []
        for Xk in X:
            w_ = min(max((rt_ - math.hypot(float(Xk[0, 2]) - b0[0], float(Xk[1, 2]) - b0[1])) / max(rt_ - ri_, 1e-3), 0.0), 1.0)
            out.append(XO.from_xytheta(float(Xk[0, 2]), float(Xk[1, 2]), self._yaw_lock + w_ * dy))
        return out

    def _hj_window(self, qp):
        """導航到點後（離站位 0.30 m 內）的底盤參考：直線到站位，速度照減速剖面，最後 1.6/s 指數收斂；偏航差限 0.3 rad/s。"""
        bg = np.asarray(self.app_prof['base_goal'], float); X, xi = [], []
        p = np.asarray(qp[:3], float).copy()
        for _ in range(XO.N + 1):
            d_ = bg[:2] - p[:2]; dist = float(np.linalg.norm(d_)); dth = (bg[2] - p[2] + math.pi) % (2 * math.pi) - math.pi
            v = min(self._hj_v(dist), 1.6 * dist); w = max(-0.3, min(0.3, dth / 0.5))
            X.append(XO.from_xytheta(float(p[0]), float(p[1]), float(p[2])))
            vw_ = (v * d_ / dist) if dist > 1e-6 else np.zeros(2)
            c_, s_ = math.cos(p[2]), math.sin(p[2])
            xi.append(np.array([c_ * vw_[0] + s_ * vw_[1], -s_ * vw_[0] + c_ * vw_[1], w]))
            p = p + DT * np.array([vw_[0], vw_[1], w])
        return X, xi

    def _hj_init(self, q):
        vc, vh = float(self.flow.get('v_cap', 0.06)), PK.FLOW_V_HI
        d0 = float(math.hypot(q[0] - self._bg[0], q[1] - self._bg[1])); dd = (vh * vh - vc * vc) / (2.0 * HJ_A)
        tb = (d0 - HJ_DS - dd) / vh + (vh - vc) / HJ_A if d0 > HJ_DS + dd else (self._hj_v(d0) - vc) / HJ_A   # 底盤照減速剖面到 HJ_DS 的時間
        self._jq0, self._jqg = np.asarray(q[3:], float).copy(), self.q_h.copy()
        dq = float(np.abs(self._jqg - self._jq0).max())
        T = max(1.0, min(max(tb, 1.875 * dq / HJ_QD[1]), 1.875 * dq / HJ_QD[0]))
        self._hj = dict(t0=self.t, T=T, g=0.0)
        self._ev('pick_hj_start', d0=round(d0, 3), t_base=round(tb, 2), T=round(T, 2), dq_max=round(dq, 3))

    def _hj_gp(self, t_abs, d):
        """換到世界目標的進度：依底盤離站位距離；只增不減、限速；手臂內插過半才開始、擺好才到 1。"""
        hj = self._hj
        p_ = min(max((HJ_D[0] - d) / max(HJ_D[0] - HJ_D[1], 1e-6), 0.0), 1.0)
        p_ = min(max(p_, hj['g']), hj['g'] + max(t_abs - self.t, 0.0) / HJ_TG)
        return min(p_, max((t_abs - hj['t0']) / hj['T'] - 0.5, 0.0) / 0.5)

    def _hj_target(self, t_abs, Xk):
        hj = self._hj
        q_ref = self._jq0 + XE.minjerk(min(max((t_abs - hj['t0']) / hj['T'], 0.0), 1.0))[0] * (self._jqg - self._jq0)
        if isinstance(getattr(self, '_jq_refs', None), list):
            self._jq_refs.append(q_ref)
        tl0 = getattr(self, '_t_line0', None)
        u = 0.0 if tl0 is None else min(max((t_abs - tl0) / self._tls(), 0.0), 1.0)
        Tl = self._T_line(max(self._dl() * (1.0 - XE.minjerk(u)[0]), 0.0)).copy()
        ao_ = getattr(self, 'aim_off', None)
        if ao_ is not None:
            Tl[:3, 3] = Tl[:3, 3] + ao_                                 # 瞄準補償只加在指令目標（同原本）
        g_ = XE.minjerk(self._hj_gp(t_abs, float(math.hypot(Xk[0] - self._bg[0], Xk[1] - self._bg[1]))))[0]
        if g_ >= 1.0 - 1e-12:
            return Tl
        qp_ = self._qp_last                                             # 內插構型掛在「預測的實際底盤＋參考的相對移動」上：底盤落後參考幾度時手臂不必補（掛在參考底盤上 ⇒ 展開接伸手當拍 0.36 rad/s 突跳）
        if abs(t_abs - (self.t + D_STEPS * PHYS)) < 0.5 * DT:
            self._hj_X0 = (float(Xk[0]), float(Xk[1]), float(Xk[2]))
        x0, y0, a0 = self._hj_X0; c0, s0 = math.cos(a0), math.sin(a0); dx, dy = float(Xk[0]) - x0, float(Xk[1]) - y0
        rx, ry = c0 * dx + s0 * dy, -s0 * dx + c0 * dy; cq, sq = math.cos(float(qp_[2])), math.sin(float(qp_[2]))
        Tj = K.fk(np.r_[float(qp_[0]) + cq * rx - sq * ry, float(qp_[1]) + sq * rx + cq * ry, float(qp_[2]) + float(Xk[2]) - a0, q_ref], 'link_tcp')
        T = np.eye(4)
        T[:3, 3] = (1.0 - g_) * Tj[:3, 3] + g_ * Tl[:3, 3]
        T[:3, :3] = Tj[:3, :3] @ _exp_R(g_ * _log_R(Tj[:3, :3].T @ Tl[:3, :3]))
        return T

    def _flow_vc(self, qp):
        if getattr(self, '_hj', None) is None or self.phase != 'APPROACH' or self.task != 'handle':
            return super()._flow_vc(qp)
        b0 = self.flow['b0']
        return self._hj_v(math.hypot(float(qp[0]) - float(b0[0]), float(qp[1]) - float(b0[1])))

    def _handle_qpost(self, t_abs):
        if self.q_h0 is None:
            self.q_h0 = self.q_arm_now.copy() if self.q_arm_now is not None else self.q_h.copy()
        u = XE.minjerk(min(max((self._pt(t_abs) - self.t_ph0) / max(self.T_app - PK.T_SETTLE, 1e-6), 0.0), 1.0))[0]
        return (1.0 - u) * self.q_h0 + u * self.q_h

    def _held_handle(self):
        f, fm = self.finger_force, self.finger_meas
        return f is not None and fm is not None and all(abs(float(x) - H_FQ) <= H_FQ_TOL for x in fm) and float(sum(f)) >= H_FSUM

    def _pull_s(self, t_abs):
        return self.open_m * XE.minjerk(min(max((t_abs - self.t_ph0) / self.T_pull, 0.0), 1.0))[0]

    def _pull_target(self, t_abs):
        T = self.T_p0.copy()
        T[:3, 3] = T[:3, 3] + self._pull_s(t_abs) * self.pull
        return T

    def _regrasp_dz(self):
        """重夾每次再深：關抽屜（close_mode）6 mm 追抽屜被推動；開抽屜 2 mm。"""
        return REGRASP_DZ if getattr(self, 'close_mode', False) else REGRASP_DZ_OPEN

    def _lift_delay(self):
        """抬升起點（退出名目時間比例）：重夾每次再深 REGRASP_DZ ⇒ 手指多跨在橫桿上，要先多退這麼多才抬（11/25 第 146 趟重夾一次後退出中抬升，下指頂到橫桿 42 N 鎖存）。
        取 r 使 minjerk(r)·S_RET ≥ 名目退量（minjerk(LIFT_DELAY)·S_RET）＋額外深度＋2 mm。"""
        extra_ = self._regrasp_dz() * float(getattr(self, 'regrasp_n', 0) or 0)
        if extra_ <= 0.0 or RET_LIFT_DEPTH_K <= 0.0:
            return LIFT_DELAY
        need_ = XE.minjerk(LIFT_DELAY)[0] * P.S_RET + RET_LIFT_DEPTH_K * (extra_ + 0.002)
        for r_ in np.linspace(LIFT_DELAY, 0.85, 51):
            if XE.minjerk(r_)[0] * P.S_RET >= need_:
                return float(r_)
        return 0.85

    def _aim_keep(self):
        ao_ = getattr(self, 'aim_off', None)
        if not AIM_KEEP or self.task != 'handle' or getattr(self, 'app_tol_fy', None) is None or ao_ is None:
            return np.zeros(3)
        if self.phase in ('UNBIND', 'FINGERS', 'RETREAT'):            # 放手後：再加閉爪瞬間實測的殘餘下垂（目標−實測；手指合上被橫桿推正 ⇒ 放手又會掉回這個量）
            return np.asarray(ao_, float) + getattr(self, 'aim_res', np.zeros(3))
        return np.asarray(ao_, float)

    def _tcp_meas(self, q):
        """AIM_KEEP：放手前後的保持／退開基準用實測 TCP（預測狀態不含下垂，會高估）；沒有實測或關閉時＝預測。"""
        qm_ = getattr(self, '_q_meas', None)
        return K.fk(qm_ if (AIM_KEEP and qm_ is not None) else q, 'link_tcp')

    def _ret_target(self, t_abs):
        r = min(max((t_abs - self.t_ph0) / T_RET_DR, 0.0), 1.0)
        ux = XE.minjerk(r)[0]
        if RET_CLEAR > 0.0:                                            # 11/25 第 146 趟：退出依時間 35% 就抬，實際 TCP 只退 3 mm 仍跨在橫桿上 ⇒ 下指頂橫桿 42 N 鎖存（142 也是先抬後退、僅剛好沒碰）⇒ 實測沿退出方向退滿 RET_CLEAR 才開始抬
            lt_ = getattr(self, '_lift_t0', None)
            uz = 0.0 if lt_ is None else XE.minjerk(min(max((t_abs - lt_) / max(T_RET_DR * (1.0 - LIFT_DELAY), 1e-3), 0.0), 1.0))[0]
        else:
            ld_ = self._lift_delay()
            uz = XE.minjerk(min(max((r - ld_) / (1.0 - ld_), 0.0), 1.0))[0]
        T = self.T_rel_r0.copy()
        uc = XE.minjerk(min(r / 0.15, 1.0))[0]                         # 開合軸對中：退開前段把張開的兩指移回橫桿中心（Isaac 97：上指只剩 ~2.5 mm 餘隙，水平退開時壓著橫桿把抽屜拖出 6.7 mm）
        T[:3, 3] = T[:3, 3] + ux * self.dvec_b + uz * np.array([0.0, 0.0, RET_LIFT]) + uc * getattr(self, 'dc_b', np.zeros(3))
        if AIM_KEEP:
            T[:3, 3] = T[:3, 3] + (1.0 - uz) * getattr(self, 'aim_b', np.zeros(3))   # 下垂補償：退開中保留、隨抬升淡出
        return T

    # ---- DR_PUSH_CLOSE：夾著筆推抽屜
    def _push_begin(self, q):
        import drawer_push as DP
        self._pushed, self._push_led = True, False
        self.pp = DP.PushPath(K.fk(q, 'link_tcp'), np.asarray(q[:3], float), dict(self.push, q_open=float(self.q_open)))
        self.t_push0 = self.t
        self._goto('PUSH_OVER', To=round(self.pp.To, 2), Tp=round(self.pp.Tp, 2), start=[round(self.pp.p0, 4), round(self.pp.x0, 4), round(self.pp.z0, 4)], base_end=[round(float(x), 4) for x in self.pp.base(1e9)])

    def _advance_push(self, q):
        import drawer_push as DP
        pp, tau = self.pp, self.t - self.t_push0
        p, x, z = pp.pxz(K.fk(q, 'link_tcp'))
        if self._lost():
            self._stop('lost_during_push', phase=self.phase, finger=None if self.finger_meas is None else [round(float(v), 5) for v in self.finger_meas])
        elif self.phase == 'PUSH_OVER':
            if tau >= pp.To - 1e-9:
                dz, dx, dp = z - DP.ZP, x - pp.x1, p - pp.p1
                if -0.012 <= dz <= 0.006 and abs(dx) <= 0.04 and dp >= -0.02:   # 高度對（外殼下緣頂得到橫桿、相機支架高過橫桿）、還在橫桿外側 ⇒ 才開始推
                    self.t_push0 = self.t - pp.To                     # 沒等 ⇒ 不變；有等 ⇒ 推的時鐘從現在起
                    self._goto('PUSH', dz_mm=round(dz * 1e3, 1), dx_mm=round(dx * 1e3, 1), dp_mm=round(dp * 1e3, 1), wait=round(tau - pp.To, 2))
                elif tau > pp.To + PUSH_TO_S:
                    self._stop('push_over_not_reached', dz_mm=round(dz * 1e3, 1), dx_mm=round(dx * 1e3, 1), dp_mm=round(dp * 1e3, 1))
        elif self.phase == 'PUSH':
            self.q_open = min(float(self.q_open), pp.open_est(p))
            D.set_open(self.q_open)
            if not self._push_led and tau >= pp.To + pp.Tp - PUSH_LEAD:
                self._push_led = True
                self._ev('pick_dr_closing', q_open=round(self.q_open, 4))
            if p <= pp.p2 + PUSH_DONE:
                self._ev('pick_dr_closed', q_open=round(self.q_open, 4), pushed=True, dz_mm=round((z - DP.ZP) * 1e3, 1), base=[round(float(v), 4) for v in q[:3]])
                self._push_to_bin(q)
            elif tau > pp.To + pp.Tp + PUSH_TO_S:
                self._stop('push_not_reached', left_mm=round((p - pp.p2) * 1e3, 1), q_open=round(self.q_open, 4))

    def _sweep_X(self, Qs):
        """推抽屜：停止掃掠往前看的每一點，抽屜開度＝手在那一點會把它推到哪（整段用現在的開度 ⇒ 手往前 1–3 cm 就算成撞到把手支柱、被擋下，pg_A12r 停 1.2 s）。"""
        X = super()._sweep_X(Qs)
        if self.task == 'marker' and self.phase == 'PUSH':
            X = np.column_stack([X, [min(float(self.q_open), self.pp.open_est(self.pp.pxz(K.fk(qs, 'link_tcp'))[0])) for qs in Qs]])
        return X

    def _push_to_bin(self, q):
        import door_fast_kin as DFK
        q0 = np.asarray(q[3:], float).copy(); T_ = K.fk(q, 'link_tcp').copy()
        T_[2, 3] += PUSH_UP; T_[:2, 3] += PUSH_BACK * self.pp.pu
        qu, r_, sm_ = DFK.ik_closure_fc(T_, np.asarray(q[:3], float), q0)
        qu = q0 + ((np.asarray(qu, float) - q0 + math.pi) % (2 * math.pi) - math.pi)
        self.b_anchor = np.asarray(q[:3], float).copy()
        self.app_prof, self._ex_u0 = None, None                       # 從這裡起底盤照導航（起步斜坡重新算）
        self._via = None
        self._bin_start(q, 'BIN_MOVE')
        if r_ <= 1e-4 and sm_ >= 0.02 and float(np.abs(qu - q0).max()) <= 1.2:
            T1 = max(PUSH_UP_T, 1.875 * float(np.abs(qu - q0).max()) / PUSH_UP_QD); T2 = 1.875 * float(np.abs(self.bin_target - qu).max()) / (PUSH_BIN_QD if PUSH_BIN_QD > 0.0 else PK.BIN_QD)
            self._via = dict(q_up=qu, T1=T1, T2=T2, lag=PUSH_VIA * T1)
            self.T_bm = PUSH_VIA * T1 + T2 + 0.3
        self._ev('pick_push_to_bin', via=self._via is not None, T=round(self.T_bm, 2))

    def _bin_q(self, t_abs):
        v_ = getattr(self, '_via', None)
        if v_ is None or self.phase != 'BIN_MOVE':
            return super()._bin_q(t_abs)
        el = t_abs - self.t_ph0
        a_ = XE.minjerk(min(max(el / v_['T1'], 0.0), 1.0))[0]; b_ = XE.minjerk(min(max((el - v_['lag']) / v_['T2'], 0.0), 1.0))[0]
        return self.q_b0 + a_ * (v_['q_up'] - self.q_b0) + b_ * (self.bin_target - v_['q_up'])

    def _advance(self, q):
        el = self.t - self.t_ph0
        if self.task == 'marker' and self.phase in ('PUSH_OVER', 'PUSH'):
            self._advance_push(q)
            return
        if getattr(self, '_hj', None) is not None and self.phase == 'APPROACH' and self.task == 'handle':
            self._hj['g'] = max(self._hj['g'], min(self._hj_gp(self.t + DT, float(math.hypot(q[0] - self._bg[0], q[1] - self._bg[1]))), self._hj['g'] + DT / HJ_TG))
        if AIM_KEEP and self.task == 'handle' and self.phase == 'CLOSE' and getattr(self, '_res_t0', None) != self.t_ph0:   # 剛進閉爪（手指還沒碰到）：量殘餘下垂，只取開合軸
            self._res_t0 = self.t_ph0
            yv_ = self.T_grasp[:3, 1]
            self.aim_res = float(np.clip(float((self.T_grasp[:3, 3] - self._tcp_meas(q)[:3, 3]) @ yv_), -0.008, 0.008)) * yv_
        if self.task == 'handle':
            if self.phase == 'UNFOLD' and PK.P.PARK_STRICT:            # 嚴格停車：底盤到站停穩前不展開（起點構型隨時重取、時程凍結）
                self._park_hold_arm = self._park_wait_base(q, 'unfold')
                if self._park_hold_arm:
                    self.t_ph0 = self.t
                    self.q_unf0 = np.asarray(q[3:], float).copy()
                    self.T_unf = 1.875 * float(np.abs(Q_UNFOLD - self.q_unf0).max()) / getattr(self, '_unf_qd', UNF_QD) + 0.5
                    return
            if self.phase == 'UNFOLD':
                if self.q_unf0 is None:
                    self.q_unf0 = np.asarray(q[3:], float).copy()
                    self.T_unf = 1.875 * float(np.abs(Q_UNFOLD - self.q_unf0).max()) / getattr(self, '_unf_qd', UNF_QD) + 0.5
                if el >= self.T_unf and float(np.abs(np.asarray(q[3:], float) - Q_UNFOLD).max()) <= UNFOLD_TOL:
                    self.T_rel0 = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')   # 接近剖面自展開後的構型起算（同拍 _solve 即用；s57 設 None ⇒ 崩潰）
                    self._goto('APPROACH', unfold_s=round(el, 2))
                    if self._hj_on:
                        self._hj_init(q)
                    pe_ = getattr(self, 'pending_ext', None)
                    if pe_ is not None:
                        self.pending_ext = None
                        self.path_ext(pe_[0], self.t)
                elif el > self.T_unf + PK.PH_TO_S:
                    self._stop('unfold_not_reached', err=round(float(np.abs(np.asarray(q[3:], float) - Q_UNFOLD).max()), 4))
                return
            if self.phase == 'CONFIRM':
                if getattr(self, '_reopen_t', None) is not None:          # 重夾：等手指張開（≥7.5 mm 或 0.8 s）⇒ 目標沿工具軸再深 REGRASP_DZ ⇒ 回閉爪
                    fm_ = self.finger_meas
                    vr_ = getattr(self, '_vis_redo', False)
                    if ((fm_ is not None and float(np.min(fm_)) >= 0.0075) or self.t - self._reopen_t > 0.8) and (not vr_ or self.t - self._reopen_t >= VIS_REDO_MIN_S):
                        dz_ = 0.0 if vr_ else self._regrasp_dz()       # 晚到視覺重夾：目標已沿拉出方向平移，不另加深
                        self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + dz_ * self.T_grasp[:3, 2]
                        self._reopen_t, self.n_ev, self._vis_redo = None, 0, False
                        self._goto('CLOSE', retry=int(self.regrasp_n), dz_mm=round(dz_ * 1e3, 1), vis_redo=vr_)
                    return
                self.n_ev = self.n_ev + 1 if self._held_handle() else 0
                if self.n_ev * DT >= PK.EVID_S - 1e-9:
                    self.T_p0 = K.fk(q, 'link_tcp')
                    self.b_p0 = np.asarray(q[:3], float).copy()
                    if self.motm is not None and self.m_s0 is not None:   # 移動中抓把手：拉開起點取路線參考位置（底盤不停，橫移速度指數衰減）
                        b0_, e_ = np.asarray(self.motm['b0'], float), np.asarray(self.motm['e'], float)
                        s_c = self._motm_s(self.t)
                        self.b_p0 = np.array([b0_[0] + s_c * e_[0], b0_[1] + s_c * e_[1], float(b0_[2])])
                    self.dr_attach = True                             # 夾住證據成立 ⇒ 執行端 FixedJoint 夾爪↔抽屜（理想抓持，同門把）
                    self._n_lost = 0
                    self._goto('PULL', finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas],
                               force=None if self.finger_force is None else [round(float(x), 3) for x in self.finger_force])
                elif el > (PK.MOTM_EVID_TO_S if self.motm is not None else PK.EVID_TO_S) and self.task == 'handle' and getattr(self, 'regrasp_n', 0) < REGRASP_MAX:
                    self.regrasp_n = getattr(self, 'regrasp_n', 0) + 1           # 證據不成立（Isaac 103 夾空、108 單指受力 1.1 mm）：張開、再深 2 mm 重夾（深度窗口窄，名目淺 1–2 mm 即失敗）
                    self.finger_cmd, self._reopen_t, self.n_ev = P.FINGER_OPEN, self.t, 0
                    self._ev('pick_dr_regrasp_retry', n=int(self.regrasp_n), close_mode=bool(getattr(self, 'close_mode', False)),
                             finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas],
                             force=None if self.finger_force is None else [round(float(x), 3) for x in self.finger_force])
                elif el > (PK.MOTM_EVID_TO_S if self.motm is not None else PK.EVID_TO_S):   # 移動中：證據窗有限
                    self._stop('handle_grasp_evidence_timeout', finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas],
                               force=None if self.finger_force is None else [round(float(x), 3) for x in self.finger_force])
                return
            if self.phase == 'PULL':
                Tc = K.fk(q, 'link_tcp')
                if getattr(self, 'close_mode', False):                # 推回：開度＝原開度 − 推入量
                    self.q_open = max(0.0, self.open0 - max(0.0, float(np.dot(Tc[:3, 3] - self.T_p0[:3, 3], self.pull))))
                else:
                    self.q_open = max(0.0, float(np.dot(Tc[:3, 3] - self.T_p0[:3, 3], self.pull)))
                D.set_open(self.q_open)
                ep = float(np.linalg.norm(Tc[:3, 3] - self._pull_target(self.t_ph0 + self.T_pull)[:3, 3]))
                if el >= self.T_pull and ep <= PULL_TOL:
                    self.b_anchor = np.asarray(q[:3], float).copy()
                    self.T_hold = self._tcp_meas(q).copy() if AIM_KEEP else Tc.copy()
                    if not getattr(self, 'close_mode', False):
                        self.T_bar_hold = Tc.copy()                         # 拉開終點握著橫桿時的實際 TCP（關抽屜再夾的目標，見 next_app dr_close）
                    self.dr_release = True
                    self._ev('pick_dr_closed_pushed' if getattr(self, 'close_mode', False) else 'pick_dr_pulled', q_open=round(self.q_open, 4), err_mm=round(ep * 1e3, 2))
                    self._goto('UNBIND')
                elif el > self.T_pull + PK.PH_TO_S:
                    self._stop('pull_not_reached', err_mm=round(ep * 1e3, 2), q_open=round(self.q_open, 4))
                if not self._held_handle():
                    self._n_lost = getattr(self, '_n_lost', 0) + 1
                    if self._n_lost >= LOST_TICKS:
                        self._stop('lost_handle_during_pull')
                else:
                    self._n_lost = 0
                return
            if self.phase == 'UNBIND':
                if self.dr_unbound:
                    self.finger_cmd = P.FINGER_OPEN
                    self._goto('FINGERS')
                elif el > P.UNBIND_TO_S:
                    self._stop('drawer_unbind_ack_timeout')
                return
            if self.phase == 'FINGERS':
                fm = self.finger_meas
                if fm is not None and min(fm) >= P.FINGER_OK:
                    W.FINGER_Q = float(np.mean(fm))
                    Tc = self._tcp_meas(q)
                    self.T_rel_r0 = np.linalg.inv(_T3(q[:3])) @ Tc
                    self.dvec_b = _T3(self.b_anchor)[:3, :3].T @ (-P.S_RET * Tc[:3, 2])   # 沿接近軸（工具 z）反向
                    self.dc_b = np.zeros(3)
                    self.aim_b = _T3(q[:3])[:3, :3].T @ self._aim_keep()
                    if AIM_KEEP:
                        self._ev('dr_aim_keep', aim_mm=[round(float(x) * 1e3, 2) for x in np.asarray(self.aim_off, float)], res_mm=[round(float(x) * 1e3, 2) for x in getattr(self, 'aim_res', np.zeros(3))])
                    if RET_CENTER and self.task == 'handle' and getattr(self, 'T_grasp', None) is not None:
                        c_ = self.T_grasp[:3, 3] + float(self.q_open) * self.pull       # 橫桿目前位置（抓取點＋拉出位移）
                        yv_ = self.T_grasp[:3, 1]
                        d_ = float(np.clip(float((c_ - Tc[:3, 3]) @ yv_), -RET_CENTER_MAX, RET_CENTER_MAX))
                        self.dc_b = _T3(q[:3])[:3, :3].T @ (d_ * yv_)
                        self._ev('dr_ret_center', dy_mm=round(d_ * 1e3, 2))
                    self._lift_t0 = None
                    self._goto('RETREAT', finger=[round(float(x), 5) for x in fm])
                elif el > P.FINGER_TO_S:
                    self._stop('finger_open_timeout', finger=None if fm is None else [round(float(x), 5) for x in fm])
                return
            if self.phase == 'RETREAT':
                T_now = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
                d_ = T_now[:3, 3] - self.T_rel_r0[:3, 3]
                moved = float(np.dot(d_, self.dvec_b)) / P.S_RET
                lifted = float(d_[2])
                if RET_CLEAR > 0.0 and getattr(self, '_lift_t0', None) is None and (moved * P.S_RET >= RET_CLEAR or el >= 2.0 * T_RET_DR):
                    self._lift_t0 = float(self.t)
                    self._ev('dr_ret_lift_start', moved_mm=round(moved * P.S_RET * 1e3, 1), el=round(el, 2))
                if el >= T_RET_DR and moved >= 0.9 * P.S_RET and lifted >= 0.9 * RET_LIFT:
                    self.T_hold = K.fk(q, 'link_tcp')
                    if getattr(self, 'close_mode', False):            # 關抽屜完成 ⇒ 關節收臂回導航姿勢（底盤照導航）⇒ RETURN
                        self._ev('pick_dr_closed', q_open=round(self.q_open, 4), retreat_m=round(moved, 4))
                        self.task = 'marker'                          # 之後 RETURN／BIN_STOW 走 TablePickCtrl 一般路徑
                        self._bin_start(q, 'BIN_STOW')
                        return
                    self._ev('pick_dr_released', q_open=round(self.q_open, 4), retreat_m=round(moved, 4), lift_m=round(lifted, 4))
                    self._goto('WAIT')
                elif el > T_RET_DR + P.PH_EXTRA_TO_S:
                    self._stop('retreat_not_reached', retreat_m=round(moved, 4), lift_m=round(lifted, 4))
                return
            if self.phase == 'WAIT':
                if el > WAIT_TO_S:
                    self._stop('observe_app_timeout')
                return
        if self.task == 'observe':
            if self.phase == 'APPROACH' and PK.P.PARK_STRICT:          # 嚴格停車：底盤到站停穩前不轉俯視（起點構型隨時重取、時程凍結），停穩後重排時程（保留關節速率下限）
                self._park_hold_arm = self._park_wait_base(q, 'observe')
                if self._park_hold_arm:
                    self.t_ph0 = self.t
                    self.T_rel0 = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
                    if self.q_obs is not None:
                        self.q_obs0 = np.asarray(q[3:], float).copy()
                    return
                if not getattr(self, '_park_retimed', False):
                    self._park_retimed = True
                    self.t_ph0 = self.t
                    T_ = min(float(self.T_app), PK.P.PARK_T_MIN)
                    if self.q_obs is not None:
                        self.q_obs0 = np.asarray(q[3:], float).copy()
                        T_ = max(T_, 1.875 * float(np.abs(self.q_obs - self.q_obs0).max()) / OBS_QD + PK.T_SETTLE)
                    self.T_app, self.T_b, self.t_l0 = T_, max(1.5, T_ - 1.5), max(0.5, T_ - 2.5)
                    self._ev('park_retime', T=round(self.T_app, 3), task='observe')
                    return
            if self.phase == 'APPROACH':
                if self.T_rel0 is None:
                    self.T_rel0 = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
                if self.q_obs is not None and self.q_obs0 is None:
                    self.q_obs0 = np.asarray(q[3:], float).copy()
                Tc = K.fk(q, 'link_tcp')
                if self.q_obs is not None:                            # 關節空間俯視：完成判定用相對底盤誤差（底盤由導航收斂）
                    Tt = K.fk(np.r_[np.zeros(3), self.q_obs], 'link_tcp'); Tr = np.linalg.inv(_T3(q[:3])) @ Tc
                    ep = float(np.linalg.norm(Tr[:3, 3] - Tt[:3, 3])); er = math.degrees(float(np.linalg.norm(_log_R(Tt[:3, :3].T @ Tr[:3, :3]))))
                else:
                    ep = float(np.linalg.norm(Tc[:3, 3] - self.T_grasp[:3, 3]))
                    er = math.degrees(float(np.linalg.norm(_log_R(self.T_grasp[:3, :3].T @ Tc[:3, :3]))))
                v_ = float(np.linalg.norm(Tc[:3, 3] - self._tc_obs)) / (NPH * PHYS) if getattr(self, '_tc_obs', None) is not None else 9.0
                self._tc_obs = Tc[:3, 3].copy()
                early_ = PK.EARLY and el >= self.T_app - PK.T_SETTLE and ep <= 0.004 and er <= 1.0 and v_ <= PK.EARLY_V   # 12/25 到位就開始看筆（PICK_EARLY；預設關）
                if (el >= self.T_app or early_) and ep <= OBS_TOL_M and er <= OBS_TOL_DEG:
                    self.b_anchor = np.asarray(q[:3], float).copy()
                    self._ev('pick_dr_observing', ep_mm=round(ep * 1e3, 2), er_deg=round(er, 2), base=[round(float(x), 4) for x in q[:3]])
                    self._goto('OBSERVE')
                elif el > self.T_app + PK.PH_TO_S:
                    self._stop('observe_not_reached', ep_mm=round(ep * 1e3, 2), er_deg=round(er, 2))
                return
            if self.phase == 'OBSERVE':
                if el > WAIT_TO_S:
                    self._stop('marker_app_timeout')
                return
        if self.task == 'marker' and self.phase == 'CARRY':          # 持筆收臂：完成判定用本段時長（兩段式剖面）
            T_now = np.linalg.inv(_T3(q[:3])) @ K.fk(q, 'link_tcp')
            ep = float(np.linalg.norm(T_now[:3, 3] - self._carry_target(self.t_ph0 + T_CARRY_DR)[:3, 3]))
            if self._lost():
                self._stop('lost_during_carry')
            elif el >= T_CARRY_DR and ep <= 0.010:
                self._ev('pick_dr_carried', carry_err_mm=round(ep * 1e3, 2))   # 監督據此送返回目標（伺服器轉發只帶事件名）
                if PK.BIN:
                    self._bin_start(q, 'BIN_MOVE')                    # 收納盒：已抬過面板頂 ⇒ 轉去放盒
                else:
                    self._goto('RETURN', carry_err_mm=round(ep * 1e3, 2))
            elif el > T_CARRY_DR + PK.PH_TO_S:
                self._stop('carry_not_reached', carry_err_mm=round(ep * 1e3, 2))
            return
        super()._advance(q)                                          # handle 的 APPROACH／CLOSE；marker 其餘段（同圓柱）
        if PUSH_NOLIFT and self.task == 'marker' and self.phase == 'LIFT' and getattr(self, 'push', None) is not None and not getattr(self, '_pushed', False):   # 夾住、理想連接已請求 ⇒ 不等抬升與確認
            self.T_rel_s0 = np.linalg.inv(PK._T3(q[:3])) @ K.fk(q, 'link_tcp')
            self._ev('pick_lifted', nolift=True, finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas])
            self._goto('CARRY')
        if PUSH and self.task == 'marker' and self.phase == 'CARRY' and getattr(self, 'push', None) is not None and not getattr(self, '_pushed', False):   # 筆抬起確認 ⇒ 直接去推抽屜
            self._push_begin(q)

    def _solve(self, q):
        if self.task == 'marker' and self.phase == 'CARRY':          # 持筆收臂用近距權重（s48：W_FAR 姿態追蹤弱 ⇒ TCP 不動而夾爪傾向面板，link_eef 4.8 mm 被停）
            w_far = C0.W_FAR
            C0.W_FAR = C0.W_NEAR
            try:
                return super()._solve(q)
            finally:
                C0.W_FAR = w_far
        if self.task == 'marker' and self.phase in ('PUSH_OVER', 'PUSH'):
            return self._solve_push(q)
        if self.task == 'marker' or (self.task == 'handle' and (self.phase in ('APPROACH', 'CLOSE', 'ALIGN') or (self.flow and self.phase == 'CONFIRM'))):   # 照導航：確認夾住時底盤仍照導航（限速），TCP 世界固定在把手
            return super()._solve(q)
        qp, sp = self._pred(q)
        t_eff = self.t + D_STEPS * PHYS
        X, xi, obs, umin0, src = G.MovingGraspCtrl.nav_window(self, q, qp)
        if obs is None:
            return None, 'nav_obstacles_stale'
        Xp = [(float(Xk[0, 2]), float(Xk[1, 2]), math.atan2(float(Xk[1, 0]), float(Xk[0, 0]))) for Xk in X]
        tcp_rel, q_post = False, None
        if self.task == 'handle' and self.phase == 'UNFOLD':
            if self.q_unf0 is None:
                self.q_unf0 = np.asarray(q[3:], float).copy()
                self.T_unf = 1.875 * float(np.abs(Q_UNFOLD - self.q_unf0).max()) / getattr(self, '_unf_qd', UNF_QD) + 0.5
            Ts = [K.fk(np.r_[np.zeros(3), self._unf_q(t_eff + k * DT)], 'link_tcp') for k in range(XO.N + 1)]
            q_post = np.array([self._unf_q(t_eff + (k + 1) * DT) for k in range(XO.N)])
            tcp_rel, w_p = True, C0.W_FAR                             # 底盤照導航前端／收斂到把手底盤位（nav_window）
            if self._hj_on and src in ('nav', 'base_goal'):            # 12/25 DR_JBLEND：展開中就照同一條減速剖面靠近（原：0.26 m/s 直到到點當拍突降 0.06）
                if src == 'base_goal':
                    X, xi = self._hj_window(qp)
                else:
                    X = self._hj_yaw(qp, list(X)); xi = PK.xi_from_X(X, DT)
                    X, sc_ = P.ref_speed_cap(list(X), P.REF_VCAP_K * self._hj_v(math.hypot(float(qp[0]) - self._bg[0], float(qp[1]) - self._bg[1])), DT, P.REF_WCAP, yaw0=P.yaw_ref_state(self, qp, X, P.REF_WCAP, DT))
                    if sc_:
                        xi = PK.xi_from_X(X, DT)
            if getattr(self, 'close_mode', False) and CLOSE_UNF_ANCHOR:  # 關抽屜再夾：已在櫃前（離把手底盤位 ~0.3 m）⇒ 展開段底盤錨定（Isaac 102／替身 s216d：展開 3.9 s 中照導航轉走 2.5–2.7 rad ⇒ 接近第一拍邊大轉邊伸手、自身淨空 5 mm／計算 >125 ms）
                if getattr(self, 'b_unf', None) is None:
                    self.b_unf = np.asarray(q[:3], float).copy()
                    self._ev('pick_close_unfold_anchor', base=[round(float(x), 4) for x in self.b_unf], goal=[round(float(x), 4) for x in self.app_prof['base_goal']])
                X, xi = self._bg_window(qp, CLOSE_UNF_V)                               # Isaac 104：原地錨定（取筆站位離櫃近）⇒ 展開掃到抽屜前板 4.3 mm ⇒ 改為直線收斂到關抽屜站位、偏航取模限 0.3 rad/s（不吃導航路徑方向）
                umin0, src = float('nan'), 'base_goal'
        elif self.task == 'observe' and self.q_obs is not None and self.q_obs0 is not None and self.phase in ('APPROACH', 'OBSERVE'):
            if self.phase == 'APPROACH':
                Ts = [self._obs_rel(t_eff + k * DT) for k in range(XO.N + 1)]
                q_post = np.array([self._obs_q(t_eff + (k + 1) * DT) for k in range(XO.N)])
            else:
                X = [XO.from_xytheta(*self.b_anchor)] * (XO.N + 1)
                xi = [np.zeros(3)] * (XO.N + 1)
                Ts = [K.fk(np.r_[np.zeros(3), self.q_obs], 'link_tcp')] * (XO.N + 1)
                q_post = np.tile(self.q_obs, (XO.N, 1))
                umin0, src = float('nan'), 'anchor'
            tcp_rel, w_p = True, (C0.W_FAR if self.phase == 'APPROACH' else C0.W_NEAR)
        elif self.task == 'observe' and self.phase == 'APPROACH':
            Ts = [self._app_target(t_eff + k * DT, Xp[k]) for k in range(XO.N + 1)]
            w_p = C0.W_FAR
        else:
            if self.phase == 'PULL':                                 # 全身拉開：底盤參考與 TCP 參考同沿拉出方向
                ss = [self._pull_s(t_eff + k * DT) for k in range(XO.N + 1)]
                if self.motm is not None and self.m_s0 is not None:   # 移動中：橫移以 TAU 指數衰減（再滑 v·TAU），同時拉開 ⇒ 底盤速度不歸零
                    e_, v_, tau_ = np.asarray(self.motm['e'], float), float(self.motm['v_g']), float(self.motm.get('tau', 1.0))
                    lat = [v_ * tau_ * (1.0 - math.exp(-max(0.0, t_eff + k * DT - self.t_ph0) / tau_)) for k in range(XO.N + 1)]
                    X = [XO.from_xytheta(self.b_p0[0] + s_ * self.pull[0] + l_ * e_[0], self.b_p0[1] + s_ * self.pull[1] + l_ * e_[1], self.b_p0[2]) for s_, l_ in zip(ss, lat)]
                else:
                    X = [XO.from_xytheta(self.b_p0[0] + s_ * self.pull[0], self.b_p0[1] + s_ * self.pull[1], self.b_p0[2]) for s_ in ss]
                xi = PK.xi_from_X(X, DT)                              # 拉開參考在動（含 MotM 橫移衰減）⇒ 參考體速度跟著給（s102d 同因）
                Ts = [self._pull_target(t_eff + k * DT) for k in range(XO.N + 1)]
                if AIM_KEEP:                                          # 到位判定仍對 _pull_target（不含補償）
                    for T_ in Ts:
                        T_[:3, 3] = T_[:3, 3] + self._aim_keep()
            else:
                X = [XO.from_xytheta(*self.b_anchor)] * (XO.N + 1)
                xi = [np.zeros(3)] * (XO.N + 1)
                if self.phase == 'RETREAT':
                    Ts = [self._ret_target(t_eff + k * DT) for k in range(XO.N + 1)]
                    tcp_rel = True
                elif self.phase in ('OBSERVE',):
                    Ts = [self.T_grasp] * (XO.N + 1)
                else:                                                 # CONFIRM（handle）、WAIT：保持
                    Th_ = (self.T_hold if self.T_hold is not None else self.T_grasp).copy()
                    if self.phase in (('CLOSE', 'CONFIRM', 'UNBIND', 'FINGERS') if AIM_KEEP and self.task == 'handle' else ('CLOSE', 'CONFIRM')) and getattr(self, 'app_tol_fy', None) is not None and getattr(self, 'aim_off', None) is not None:
                        Th_[:3, 3] = Th_[:3, 3] + (self._aim_keep() if AIM_KEEP else self.aim_off)            # 閉爪／確認沿用接近段收斂的瞄準補償（凍結；否則下垂回來又單指）
                    Ts = [Th_] * (XO.N + 1)
                    if self.phase == 'CONFIRM' and self.motm is not None and self.m_s0 is not None:   # 移動中確認夾住：底盤沿路線不停，TCP 世界固定在把手
                        X, xi = self._motm_ref(t_eff)
                        Ts = [Th_] * (XO.N + 1)                       # TCP 世界固定在把手（含凍結的瞄準補償）
            umin0, src = float('nan'), 'anchor' if self.phase != 'PULL' else 'pull'
            w_p = C0.W_NEAR if self.phase in ('CONFIRM', 'PULL', 'OBSERVE') else C0.W_FAR
        arm = dict(mode='active', K=K, tcp='link_tcp', q_arm=qp[3:], s_arm=sp, u_arm_prev=self.u_prev[3:], model=self.cfg.arm_model, T_seq=np.array(Ts), w_p=w_p,
                   lo=PK.arm_lim(qp[3:])[0], hi=PK.arm_lim(qp[3:])[1], tcp_rel_base=tcp_rel, qp_solver='gi', **B.W_ARM)
        if q_post is not None:
            arm.update(q_post=q_post, w_q=W_Q_OBS)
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
        self.wg_log.append((round(self.t, 3), self.task + ':' + self.phase, round((time.perf_counter() - w0) * 1e3, 2), str(r.status), src, len(obs), int(r.cbf_active)))
        if not np.isfinite(np.asarray(r.u_opt, float)).all():
            return None, 'wgmpc_nonfinite'
        return P.wg_result(self, r, src)


    def _solve_push(self, q):
        """推抽屜：手（世界座標）與底盤的參考都照同一條時間軸（同拉開段的作法）；障礙物限制照舊由導航前端給。"""
        import time
        qp, sp = self._pred(q)
        obs = G.MovingGraspCtrl.nav_window(self, q, qp)[2]
        if obs is None:
            return None, 'nav_obstacles_stale'
        if PUSH_NOSTATIC:
            obs = [o_ for o_ in obs if not o_.get('static')]
        pp, tau0 = self.pp, self.t + D_STEPS * PHYS - self.t_push0
        ts = [tau0 + k * DT for k in range(XO.N + 1)]
        X = [XO.from_xytheta(*pp.base(t_)) for t_ in ts]; xi = PK.xi_from_X(X, DT)
        Ts = [pp.tcp(min(t_, pp.To) if self.phase == 'PUSH_OVER' else t_) for t_ in ts]   # 還沒確認高度與位置前，預看不進到「推」
        arm = dict(mode='active', K=K, tcp='link_tcp', q_arm=qp[3:], s_arm=sp, u_arm_prev=self.u_prev[3:], model=self.cfg.arm_model, T_seq=np.array(Ts), w_p=C0.W_NEAR,
                   lo=PK.arm_lim(qp[3:])[0], hi=PK.arm_lim(qp[3:])[1], tcp_rel_base=False, qp_solver='gi', **B.W_ARM)
        mpc = self.mpc; u_min_saved, u_max_saved = np.asarray(mpc.cfg.u_min, float).copy(), np.asarray(mpc.cfg.u_max, float).copy()
        w0 = time.perf_counter()
        P.park_cap_apply(mpc, self._park_cap())
        try:
            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
        self.wg_log.append((round(self.t, 3), 'marker:' + self.phase, round((time.perf_counter() - w0) * 1e3, 2), str(r.status), 'push', len(obs), int(r.cbf_active)))
        if not np.isfinite(np.asarray(r.u_opt, float)).all():
            return None, 'wgmpc_nonfinite'
        return P.wg_result(self, r, 'push')

    def step(self, t, q, phi_meas, finger_meas=None, finger_force=None):
        self.q_arm_now = np.asarray(q[3:], float).copy()                  # 俯視關節空間時長用
        return super().step(t, q, phi_meas, finger_meas=finger_meas, finger_force=finger_force)
