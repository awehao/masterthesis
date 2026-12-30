#!/usr/bin/env python3
"""Isaac D2 執行器的介面替身（不是 Isaac、不是物理）：同 isaac_m8_house_d2.py 的 ROS 協定，供控制伺服器（world_d2_node D2_PLANT=isaac）＋監督＋導航整鏈介面核對。
受控對象＝乾跑同一運動學（8 步管線、設定點積分、一階關節＋偏置）；交權前 /cmd_vel、/far/arm_cmd 進管線；交權後每步套用 /d2/out（等待上限＝本步配速時限，沒到保持上一筆）；
綁定後門角＝TCP 繞鉸鏈（世界原點）的轉角變化（理想剛性綁定的替身）；合成觀察（幾何可見才有效、雜訊 1 mm／0.2°）與掃描同乾跑世界。
    python3 stub_isaac_d2.py OUT_PREFIX T_END"""
import json, math, os, sys, time
import numpy as np
import rclpy                                                         # noqa: E402
from geometry_msgs.msg import Twist                                  # noqa: E402
from nav_msgs.msg import Odometry                                    # noqa: E402
from rclpy.node import Node                                          # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy                  # noqa: E402
from rosgraph_msgs.msg import Clock                                  # noqa: E402
from sensor_msgs.msg import JointState, LaserScan                    # noqa: E402
from std_msgs.msg import Float64MultiArray, String                   # noqa: E402
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, 'far_dry'))
ROS_PRE = ('rclpy', 'std_msgs', 'geometry_msgs', 'nav_msgs', 'sensor_msgs', 'tf2_msgs', 'tf2_ros', 'rosgraph_msgs', 'builtin_interfaces', 'rcl_interfaces', 'rosidl_runtime_py')
_snap = {k_: v_ for k_, v_ in sys.modules.items() if k_.split('.')[0] in ROS_PRE}   # 同 world_d2_node：專案模組匯入後還原 ROS 模組
import door_exit_ctrl as XE                                          # noqa: E402
import door_body_model as BM                                         # noqa: E402
import wrist_v0_capture as W0                                        # noqa: E402
for k_ in [k_ for k_ in sys.modules if k_.split('.')[0] in ROS_PRE and k_ not in _snap]:
    sys.modules.pop(k_, None)
sys.modules.update(_snap)
import world_node as WN                                              # noqa: E402
import world_sync as WSY                                              # noqa: E402

K = XE.K
PHYS, D = 0.01, 8
OUT, T_END = sys.argv[1], float(sys.argv[2])
RTF = float(os.environ.get('D2_RTF', '0.3'))
START = np.array([float(x) for x in os.environ.get('D2_START', '1.5,-2.8,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018').split(',')], float)
ident = json.load(open(os.path.join(HERE, 'results', 'wgmpc_arm_sp_ident_free4.json'))); al = np.asarray(ident['alpha'], float)
RUN = os.path.join(HERE, 'runs', 'm8house_door_full_2')
P_ = np.load(os.path.join(RUN, 'plan.npz')); T_true = P_['T_WH_bind']; phi0 = float(P_['phi_bind'])
END_AT = os.environ.get('D2_END_AT', '')                             # 12/15 B1：世界節點依控制事件收尾（段落評估）；空＝原本
PHI_START = math.radians(float(os.environ['D2_PHI0_DEG'])) if os.environ.get('D2_PHI0_DEG') else None   # 12/15 B1 茶几段起點：門扇起始角（已開門、未綁定）；未設＝原本（閉門 phi_bind）
R_REM = int(os.environ.get('D2_R_REM', '3'))
R_ = json.load(open(os.path.join(RUN, 'result.json'))); Dst = np.array(R_['I_insert']['d_hat'])
Lg = np.load(os.path.join(RUN, 'log.npz'))['rows']; E4 = Lg[Lg[:, 1] == 4][-1]; q_b = np.r_[E4[5:8], E4[8:14]]   # 同 door_ahead_case
bodies = BM.arm_bodies(K); G_b = BM.arm_gravity(K, q_b, bodies)
dq = lambda q9: Dst + (BM.arm_gravity(K, q9, bodies) - G_b) / 600.0   # noqa: E731
Kc = np.array([[465.6028747558594, 0.0, 320.0], [0.0, 465.60284423828125, 240.0], [0.0, 0.0, 1.0]])
# 12/26 深夜 里程誤差：STUB_ODO="前後比例,左右比例,轉角比例,拉回時間 s,抽樣編號[,開始時機]"（一倍標準差；0.01＝1%）。控制端拿到的底盤位置 qo 用「有誤差的車身速度」積分，
#   再以時間常數慢慢拉回真值（＝地圖定位在修正；0＝不拉回）。相機看到的東西相對車身是真的 ⇒ 換到里程座標就跟著偏。開始時機：unbind＝開門放手之後（預設）、start＝一開始。空＝關＝原行為
_odo = [x_ for x_ in (os.environ.get('STUB_ODO') or os.environ.get('D2_ODO_ERR', '')).split(',') if x_]
ODO = None if len(_odo) < 5 else dict(sx=float(_odo[0]), sy=float(_odo[1]), sg=float(_odo[2]), tau=float(_odo[3]), seed=int(_odo[4]), at=_odo[5] if len(_odo) > 5 else 'unbind')
ARC_PHYS = os.environ.get('STUB_ARC', '1') == '1'
LASER = None                                                          # 12/27 雷射修正里程（D2_LASER_ODO=1 且有里程誤差；預設關）：控制端看到的底盤位置改成雷射修正過的
CYL_NEAR = os.environ.get('STUB_CYL_NEAR', '0') == '1'              # 手腕相機靠近時（深度 <0.4 m）圓柱中段在畫面裡就算看得到，最近 0.075 m（Isaac 38 趟：到合爪前約 0.5 s 都還量得到、偏差約 1 mm）；0＝原行為（上下緣都要在畫面裡、最近 0.12 m）
HDL_NEAR = os.environ.get('STUB_HDL_NEAR', '0') == '1'
BASECAM_STUB = os.environ.get('STUB_BASECAM', '0') == '1'            # 機身相機也量圓柱（同 Isaac：車頭前緣、朝前；2.5 Hz）
T_BC = np.array([[0.0, 0.0, 1.0, 0.2606], [-1.0, 0.0, 0.0, 0.0325], [0.0, -1.0, 0.0, 0.3625], [0.0, 0.0, 0.0, 1.0]])   # 機身相機光學座標（底盤地面座標；自 Isaac 紀錄反推）
rng = np.random.default_rng(20261117)
_SC = json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'experiments', os.environ.get('M8_SCENE_REG', '20261112_m8_house_scene.json'))))
_TAB = next(f_ for f_ in _SC['furniture'] if f_['name'] == os.environ.get('CYL_FURN', 'coffee_table'))   # 12/16 後續研究 B：CYL_FURN＝放圓柱的家具（同 cyl_reach_map）；未設＝茶几
CYL_R, CYL_H, CYL_MARGIN = 0.015, 0.20, 0.05                          # 瓶子代理物規格（bottle_s0.yaml）；離桌邊 ≥0.05 m
CYL_SEED = int(os.environ.get('CYL_SEED', '0'))
if os.environ.get('CYL_XY'):
    CYL_XY = np.array([float(x) for x in os.environ['CYL_XY'].split(',')])
else:                                                                 # 桌面隨機（Howard 11/17「隨機放」；seed 登錄）
    _rc = np.random.default_rng(CYL_SEED)
    _SD = os.environ.get('CYL_SIDE')                                  # east／west：側邊緣帶隨機（同 Isaac；Howard 11/21）
    _X0, _X1 = _TAB['c'][0] - _TAB['s'][0] / 2, _TAB['c'][0] + _TAB['s'][0] / 2
    _YM = 0.25 if _SD in ('east', 'west') else CYL_MARGIN
    CYL_XY = np.array([_rc.uniform(*((_X1 - 0.18, _X1 - CYL_MARGIN) if _SD == 'east' else ((_X0 + CYL_MARGIN, _X0 + 0.18) if _SD == 'west' else (_X0 + CYL_MARGIN, _X1 - CYL_MARGIN)))),
                       _rc.uniform(_TAB['c'][1] - _TAB['s'][1] / 2 + _YM, _TAB['c'][1] + _TAB['s'][1] / 2 - _YM)])
CYL_Z0 = (float(_TAB['c'][2]) + float(_TAB['s'][2]) / 2 if os.environ.get('CYL_FURN') else float(_TAB['s'][2])) + CYL_H / 2   # 家具頂面（落地家具 c_z＝h/2 ⇒ 同原式）
WALKERS = os.environ.get('D2_WALKERS', '0') == '1'
_STATIC_ALWAYS = os.environ.get('D2_STUB_STATIC', '0') == '1'      # 11/28 W1（無行人）：Isaac 不論行人開關都放未知靜物 ⇒ 替身也載入（只放靜物、不放行人）；未設＝原行為
_OB = json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), '..', _SC['obstacles']['path']))) if (WALKERS or _STATIC_ALWAYS) else {'walkers': []}
if _STATIC_ALWAYS and not WALKERS:
    _OB = dict(_OB, walkers=[])
F_CONTACT = 0.0040                                                    # 替身：夾住圓柱時的手指開度（假設值；Isaac 由物理決定）
DRAWER = os.environ.get('D2_DRAWER', '0') == '1'                       # 抽屜任務（Howard 11/18）：把手夾持＋拉動＋筆合成觀測／夾持
if DRAWER:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import drawer_scene as DRS
    PUSH_STUB = os.environ.get("DR_PUSH_CLOSE", "0") == "1"           # 12/26 晚：夾著筆推抽屜的接觸（預設關）
    MK0 = np.array(_SC['marker']['center_world'], float); MK_YAW = math.radians(float(_SC['marker']['axis_yaw_deg']))
    if os.environ.get('D2_DRAWER_TRUE'):                               # 真實抽屜放離登錄位置（本地 dx, dy, dyaw°）⇒ 控制只能靠視覺估計（Howard 11/19）
        _dt = [float(x) for x in os.environ['D2_DRAWER_TRUE'].split(',')]
        DRS.set_pose(*DRS.offset_pose(*_dt))
        MK0 = DRS.marker_nominal(0.0); MK_YAW += math.radians(_dt[2])
    if os.environ.get('STUB_MK_SLIDE'):                                # 筆在抽屜內沿拉出方向滑動（m；Isaac 98 拉開後筆滑近前板約 9 mm ⇒ 預抓 0.08 m 淨空不足）
        MK0 = MK0 + float(os.environ['STUB_MK_SLIDE']) * np.r_[np.asarray(DRS.PULL, float)[:2] / max(float(np.linalg.norm(np.asarray(DRS.PULL, float)[:2])), 1e-9), 0.0]
    F_CONTACT_H, F_CONTACT_M = 0.0018, 0.0038                          # 26 mm 橫桿／筆對角 30.02 mm 的接觸開度（資產檔頭的官方網格推導）
CHAIN = DRAWER and os.environ.get('D2_CHAIN', '0') == '1'             # Howard 11/19：同趟 茶几圓柱 → 車尾收納盒 → 抽屜筆 → 收納盒 → 返回
BIN = os.environ.get('D2_BIN', '0') == '1'
if BIN:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import rear_bin as RBIN
LEAF = (0.0, 0.95, 0.0, 0.04)


def dead(e):
    return e


def T3(p):
    c_, s_ = math.cos(p[2]), math.sin(p[2])
    T = np.eye(4); T[:2, :2] = [[c_, -s_], [s_, c_]]; T[:2, 3] = p[:2]
    return T


def leaf_cast(p, yaw, phi, rr):
    th = yaw + WN.SCAN_MIN + np.arange(WN.SCAN_N) * WN.SCAN_INC
    c, s = math.cos(phi), math.sin(phi)
    px, py = c * p[0] - s * p[1], s * p[0] + c * p[1]
    dxw, dyw = np.cos(th), np.sin(th)
    dx, dy = c * dxw - s * dyw, s * dxw + c * dyw
    with np.errstate(divide='ignore', invalid='ignore'):
        tx0, tx1 = (LEAF[0] - px) / dx, (LEAF[1] - px) / dx
        ty0, ty1 = (LEAF[2] - py) / dy, (LEAF[3] - py) / dy
        tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
        tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
        hit = (tmax >= np.maximum(tmin, 0.0)) & np.isfinite(tmin) & (tmin > 0)
    t = np.where(hit, tmin, np.inf)
    t = np.where((t >= WN.RANGE_MIN) & (t <= WN.RANGE_MAX), t, np.inf)
    return np.minimum(rr, t)


XBIAS = np.array([float(x) for x in os.environ['STUB_ARM_XBIAS'].split(',')]) if os.environ.get('STUB_ARM_XBIAS') else None   # rad／軸
XBIAS_T0, XBIAS_RAMP = float(os.environ.get('STUB_ARM_XBIAS_T0', '14.0')), float(os.environ.get('STUB_ARM_XBIAS_RAMP', '4.0'))

CYL_DEEP = max(float(os.environ.get('PICK_CYL_DEPTH', '0') or 0) - 0.004, float(os.environ.get('STUB_CYL_DEEP', '0.003')))   # 12/30 下限 3 mm：Isaac 夾到的 121 趟有 19 趟手伸過圓柱中心 7–8.6 mm，原規則只准 7 mm、會把那些判成沒夾到   # 比原本（指尖過圓柱軸 4 mm）多伸的量
LEAF_Z = os.environ.get('STUB_LEAF_Z', '0') == '1'                     # 門扇看不看得到用多個高度判（1＝接近 Isaac 的偵測；0＝原行為）
LEAF_NEAR = float(os.environ.get('STUB_LEAF_NEAR', '0.4'))             # 多近以內就看不到門扇（m；0.4＝原行為；手腕相機的最近深度約 0.28 m，原廠模擬的偵測用 0.05 m 以上的點 ⇒ 0.4 太嚴，lg_B3 停在門扇前 0.3 m 被當成看不到）
LEAF_FAR = float(os.environ.get('STUB_LEAF_FAR', '3.0'))                # 測試用：多遠以內才看得到門扇（m；3.0＝原行為）
LEAF_PX = float(os.environ.get('STUB_LEAF_PX', '5'))                     # 測試用：門扇兩點要離影像左右邊多少像素才算看到（160 ⇒ 車頭差 4° 以上就看不到；5＝原行為）

class Stub(Node):
    def __init__(self):
        super().__init__('d2_isaac_stub')
        gm = json.load(open(os.path.join(HERE, 'far_dry', 'geom.json')))
        self.lidar_xy, self.lidar_z = np.array(gm['lidar_xy'], float), float(gm['lidar_z'])
        self.boxes, _, _ = WN.load_boxes(self.lidar_z)
        for u_ in (_OB.get('static_unknown', []) if (WALKERS or _STATIC_ALWAYS) else []):   # 未知障礙物（不進地圖、Isaac 有實體）：以旋轉方盒外接軸對齊框進射線（s/Isaac 32：替身原本沒有 ⇒ 茶几移動中夾取路線起點貼著 unknown_l5，替身過、Isaac 被 Shield 擋）
            if float(u_['size'][2]) >= self.lidar_z:
                c_, s_ = math.cos(math.radians(float(u_['yaw_deg']))), math.sin(math.radians(float(u_['yaw_deg'])))
                hx = 0.5 * (abs(c_) * float(u_['size'][0]) + abs(s_) * float(u_['size'][1])); hy = 0.5 * (abs(s_) * float(u_['size'][0]) + abs(c_) * float(u_['size'][1]))
                self.boxes.append((u_['name'], float(u_['x']) - hx, float(u_['x']) + hx, float(u_['y']) - hy, float(u_['y']) + hy))
        self.boxes = list(self.boxes)
        if DRAWER:                                                    # 抽屜櫃板（跨過雷射高度者）也進替身雷射（s49：地圖有櫃、掃描看不到 ⇒ AMCL 偏 28 cm ⇒ 把手底盤位落進膨脹區 no valid path；Isaac PhysX 雷射本來就看得到）
            for n_, c_, R_, h_ in DRS.shapes(0.0):
                if n_.startswith('drawer_cab:') and c_[2] - h_[2] <= self.lidar_z <= c_[2] + h_[2]:
                    ex_ = np.abs(R_[:2, :2]) @ h_[:2]
                    self.boxes.append((n_, float(c_[0] - ex_[0]), float(c_[0] + ex_[0]), float(c_[1] - ex_[1]), float(c_[1] + ex_[1])))
        self.q = START.copy(); self.s = self.q[3:] - dq(self.q); self.pipe = [np.zeros(9) for _ in range(D)]
        self.phi, self.t, self.n = (phi0 if PHI_START is None else PHI_START), 0.0, 0
        self.qo, self.odo_on, self.odo_log = self.q[:3].copy(), bool(ODO and ODO['at'] == 'start'), []
        if ODO:
            if os.environ.get('D2_LASER_ODO', '0') == '1':
                global LASER
                import odo_laser as _ODL
                LASER = _ODL.LaserOdo(None, WN.SCAN_MIN, WN.SCAN_INC, seed=ODO['seed']); self.ql = self.qo.copy(); self.dang = _ODL.DoorAngle() if _ODL.DOORPHI else None
            self.odo_rng = np.random.default_rng(1000 + ODO['seed']); self.odo_e = self.odo_rng.normal(0, 1, 3) * np.array([ODO['sx'], ODO['sy'], ODO['sg']])
        self.cmd, self.cmd_t, self.acmd, self.acmd_t = np.zeros(3), -1.0, np.zeros(6), -1.0
        self.out, self.n0, self.bind, self.end, self.abort = {}, None, None, False, None
        self.fing, self.last, self.stat, self.rows = 0.0089, None, dict(late=0, on_time=0), []
        self.obs_seq, self.t_next_obs, self.w0 = 0, 0.0, time.perf_counter()
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.p_clock = self.create_publisher(Clock, '/clock', 10)
        self.p_scan = self.create_publisher(LaserScan, '/scan_raw', be)
        self.p_odom = self.create_publisher(Odometry, '/odom_raw', 10)
        self.p_js = self.create_publisher(JointState, '/joint_states', 10)
        self.p_truth = self.create_publisher(Float64MultiArray, '/far/truth', 10)
        self.p_obs = self.create_publisher(Float64MultiArray, '/far/handle_obs', 10)
        self.p_cyl = self.create_publisher(Float64MultiArray, '/cyl/obs', 10)
        self.p_hdl = self.create_publisher(Float64MultiArray, '/dr/handle_obs', 10)
        self.p_leaf = self.create_publisher(Float64MultiArray, '/door/leaf_obs', 10)
        self.leaf_seq, self.t_next_leaf, self.door_close = 0, 0.0, False
        self.hdl_seq, self.t_next_hdl = 0, 0.0
        self.cyl_p, self.cyl_att, self.cyl_seq, self.t_next_cyl, self.ffor, self.fcmd_last = np.r_[CYL_XY, CYL_Z0], None, 0, 0.0, (0.0, 0.0), 0.0089
        if DRAWER:
            self.cyl_p, self.dr_q, self.dr_att, self.dr_contact, self.dr_unb = MK0.copy(), 0.0, None, False, False
        self.stage, self.in_bin, self.bin_objs = ('cyl' if CHAIN else ('drawer' if DRAWER else 'cyl')), False, []
        if CHAIN:
            self.cyl_p = np.r_[CYL_XY, CYL_Z0]                      # 串接：先圓柱（茶几），放盒後換筆
        self.p_xs = self.create_publisher(String, '/far/exec_state', 10)
        self.p_d2 = self.create_publisher(Float64MultiArray, '/d2/state', 20)
        self.p_ack = self.create_publisher(String, '/d2/ack', 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 20)
        self.create_subscription(Float64MultiArray, '/far/arm_cmd', self._acmd, 10)
        self.create_subscription(Float64MultiArray, '/d2/out', self._out, 50)
        self.create_subscription(Float64MultiArray, '/d2/seg', self._seg, 50)
        self.segs, self.bsched, self.stat = [], [], dict(seg=0, tail=0, tail_end=0, no_segment=0)
        self.tail_log = []
        self.create_subscription(String, '/d2/ctl', self._ctl, 20)
        self.ex = None
        if WSY.LIMIT_S > 0:                                           # 常駐執行器（rclpy.spin_once 每次都要把節點加入再移除，每步約 1.5 ms）
            from rclpy.executors import SingleThreadedExecutor
            self.ex = SingleThreadedExecutor(); self.ex.add_node(self)
        self.sync = WSY.WorldSync(self, lambda to_: rclpy.spin_once(self, executor=self.ex, timeout_sec=to_), lambda: self.n0, lambda: self.segs, lambda: bool(self.end or self.abort))   # 12/26 模擬加速：世界等控制器（D2_WAIT_CTRL＝0 ⇒ 不作用）

    def _cmd(self, m):
        v = np.array([m.linear.x, m.linear.y, m.angular.z]); self.cmd, self.cmd_t = v, self.t
        self.sync.released(self.n)
        if self.n0 is not None:                                       # 同 Isaac 執行器：收件步＋R_REM 生效
            k0 = self.n + R_REM
            if self.bsched and self.bsched[-1][0] >= k0:
                self.bsched[-1] = (self.bsched[-1][0], v.copy(), self.bsched[-1][2])
            else:
                vp = self.base_at(k0 - 1); self.bsched.append((k0, v.copy(), vp if vp is not None else v.copy()))

    def base_at(self, n):
        e = None
        for e_ in reversed(self.bsched):
            if e_[0] <= n:
                e = e_; break
        if e is None:
            return None
        a = min(n - e[0] + 1, 5) / 5.0
        return e[2] + a * (e[1] - e[2])

    def _seg(self, m):
        d = np.asarray(m.data, float)
        n0, ns = int(round(d[0])), int(round(d[1])); i = 2
        arm = d[i:i + 6 * ns].reshape(ns, 6); i += 6 * ns
        fg = d[i:i + ns]; i += ns
        nt = int(round(d[i])); i += 1
        self.segs.append((n0, arm, fg, d[i:i + 6 * nt].reshape(nt, 6))); self.segs = self.segs[-6:]

    def _acmd(self, m):
        if self.n0 is None and len(m.data) == 6:
            self.acmd, self.acmd_t = np.array(m.data, float), self.t

    def _out(self, m):
        d = np.asarray(m.data, float)
        self.out[int(round(d[0]))] = d[1:].copy()

    def _ctl(self, m):
        c = json.loads(m.data); w = c.get('what')
        if self.sync.ctl(w, c):
            return
        if w == 'takeover' and self.n0 is None:
            self.n0 = int(c['n0'])
        elif w == 'door_reset':                                       # 回程關門：允許第二次綁定
            self.bind, self.door_close = None, True
            self.tail_log.append(dict(t=round(self.t, 3), what='door_reset', phi_deg=round(math.degrees(self.phi), 3)))
        elif w == 'bind' and self.bind is None:
            self.bind = 'pending'
        elif w == 'unbind':
            self.bind = 'released'                                    # 放手：門角不再跟手（保持當下）
            if ODO and ODO['at'] == 'unbind':
                self.odo_on = True
            self.unbind_req = c.get('req_n')
        elif w == 'attach_drawer' and DRAWER:
            if self.dr_contact:
                self.dr_att = float(np.dot(K.fk(self.q, 'link_tcp')[:3, 3], DRS.PULL)) - self.dr_q
                self.tail_log.append(dict(t=round(self.t, 3), what='drawer_attached', q_open=round(self.dr_q, 4)))
            else:
                self.abort = 'drawer_attach_without_contact'
        elif w == 'drawer_reset' and DRAWER:                          # 關抽屜：允許第二次連接／解除
            self.dr_unb, self.dr_att = False, None
            self.tail_log.append(dict(t=round(self.t, 3), what='drawer_reset', q_open=round(self.dr_q, 4)))
        elif w == 'unbind_drawer' and DRAWER:
            self.dr_att, self.dr_unb = None, True
            self.dr_unb_req = c.get('req_n')
            self.tail_log.append(dict(t=round(self.t, 3), what='drawer_unbound', q_open=round(self.dr_q, 4), q_open_ctrl=c.get('q_open')))
        elif w == 'detach_obj' and BIN:                              # 車尾收納盒：解除連接 ⇒ 物體落入盒內（替身：直落；盒內範圍外 ⇒ 中止）
            if self.cyl_att is None:
                self.abort = 'detach_without_attach'
            else:
                Tb = T3(self.q[:3]); pl = (np.linalg.inv(Tb) @ np.r_[self.cyl_p, 1.0])[:3]
                inner = RBIN.HS[:2] - float(RBIN.SPEC['wall'])
                ok_ = bool(np.all(np.abs(pl[:2] - RBIN.C_LOC[:2]) <= inner))
                pl[2] = float(RBIN.C_LOC[2] - RBIN.HS[2] + RBIN.SPEC['bottom'] + 0.015)
                self.bin_objs.append(dict(obj=self.stage, p_base=pl.tolist(), inside=ok_, t=round(self.t, 3)))
                self.tail_log.append(dict(t=round(self.t, 3), what='obj_detached', obj=self.stage, p_base=[round(float(x), 4) for x in pl], inside=ok_))
                if not ok_:
                    self.abort = 'obj_missed_bin'
                self.cyl_att, self.in_bin = None, True
                self.p_ack.publish(String(data=json.dumps(dict(what='obj_detached', n=int(self.n), req=c.get('req_n'), obj=self.stage))))
                if CHAIN and self.stage == 'cyl':
                    self.stage, self.in_bin, self.cyl_p = 'drawer', False, MK0.copy()
        elif w == 'end':
            self.end = True
        elif w == 'abort':
            self.abort = c.get('why')

    def stamp(self):
        from builtin_interfaces.msg import Time
        s = Time(); s.sec = int(self.t); s.nanosec = int(round((self.t - int(self.t)) * 1e9))
        return s

    def bo(self):
        """控制端看到的底盤位置（沒開里程誤差＝真值）。"""
        return self.ql if LASER is not None else self.qo if ODO else self.q[:3]

    def odo_step(self, tw):
        """里程誤差：真的車身速度 tw 乘上比例誤差、加隨機走動後積分；慢慢拉回真值。"""
        if not self.odo_on:
            self.qo = self.q[:3].copy(); return
        v_ = float(np.hypot(tw[0], tw[1])); m_ = np.asarray(tw, float) * (1.0 + self.odo_e)
        if v_ > 1e-6:
            m_[:2] += self.odo_rng.normal(0, 1, 2) * np.array([ODO['sx'], ODO['sy']]) * math.sqrt(v_ / PHYS)   # 每走 1 m 標準差 s 公尺
        c_, s_ = math.cos(self.qo[2]), math.sin(self.qo[2])
        self.qo = self.qo + PHYS * np.array([c_ * m_[0] - s_ * m_[1], s_ * m_[0] + c_ * m_[1], m_[2]])
        if ODO['tau'] > 0:
            self.qo = self.qo + (self.q[:3] - self.qo) * PHYS / ODO['tau']

    def T_ow(self):
        """世界 → 里程座標。"""
        return T3(self.bo()) @ np.linalg.inv(T3(self.q[:3]))

    def cyl_seen_base(self):
        """機身相機看不看得到圓柱（中心＋上下緣都在畫面內、深度 0.28–4 m；手臂擋住不算）。"""
        Ti = np.linalg.inv(T3(self.q[:3]) @ T_BC)
        for dz in (0.0, CYL_H / 2 - 0.01, -CYL_H / 2 + 0.01):
            pc = (Ti @ np.r_[self.cyl_p + np.array([0, 0, dz]), 1.0])[:3]
            if pc[2] < 0.28 or pc[2] > 4.0:
                return False
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                return False
        return self.cyl_att is None and not self.in_bin

    def cyl_obs(self):
        """圓柱合成觀測（替身）：5 Hz；中心＋上下緣三點都在手腕相機視野內才有效；輸出圓柱中心在底盤座標（加 1 mm 雜訊）。"""
        if self.t < self.t_next_cyl - 1e-9:
            return
        self.t_next_cyl = self.t + 0.2; self.cyl_seq += 1
        Ti = np.linalg.inv(K.fk(self.q, W0.OPT)); ok = self.cyl_att is None and not self.in_bin
        near_ = CYL_NEAR and 0.075 <= float((Ti @ np.r_[self.cyl_p, 1.0])[2]) < 0.4
        for dz in ((0.0,) if near_ else (0.0, CYL_H / 2 - 0.01, -CYL_H / 2 + 0.01)):
            pc = (Ti @ np.r_[self.cyl_p + np.array([0, 0, dz]), 1.0])[:3]
            if pc[2] < (0.075 if near_ else 0.12) or pc[2] > 3.0:
                ok = False; break
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                ok = False; break
        data = [float(self.cyl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]
        if ok:
            pw = self.cyl_p + rng.normal(0, 1e-3, 3)
            data += [float(x) for x in (np.linalg.inv(T3(self.q[:3])) @ np.r_[pw, 1.0])[:3]]
        else:
            data += [float('nan')] * 3
        data.append(self.t)
        zc_ = float((Ti @ np.r_[self.cyl_p, 1.0])[2])
        self.p_cyl.publish(Float64MultiArray(data=data + [float('nan'), 0.0, zc_]))   # 第 11 欄偏航（圓柱沒有）、第 12 欄相機（0 手腕、1 機身）、第 13 欄相機到物體的深度
        if BASECAM_STUB and self.cyl_seq % 2 == 0 and self.cyl_seen_base():
            pb_ = (np.linalg.inv(T3(self.q[:3])) @ np.r_[self.cyl_p + rng.normal(0, 1e-3, 3), 1.0])[:3]
            zb_ = float((np.linalg.inv(T3(self.q[:3]) @ T_BC) @ np.r_[self.cyl_p, 1.0])[2])
            self.p_cyl.publish(Float64MultiArray(data=[float(self.cyl_seq), self.t, 1.0, *[float(x) for x in self.bo()], *[float(x) for x in pb_], self.t, float('nan'), 1.0, zb_]))

    def mk_obs(self):
        """筆合成觀測（替身）：5 Hz；筆兩端與中心都在手腕相機視野內才有效；輸出筆中心（底盤座標，1 mm 雜訊）＋筆軸偏航（底盤座標）。"""
        if self.t < self.t_next_cyl - 1e-9:
            return
        self.t_next_cyl = self.t + 0.2; self.cyl_seq += 1
        Ti = np.linalg.inv(K.fk(self.q, W0.OPT)); ok = self.cyl_att is None and self.dr_q > 0.05
        a = np.array([math.cos(MK_YAW), math.sin(MK_YAW), 0.0])
        for dl in (0.0, 0.065, -0.065):
            pc = (Ti @ np.r_[self.cyl_p + dl * a, 1.0])[:3]
            if pc[2] < 0.12 or pc[2] > 3.0:
                ok = False; break
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                ok = False; break
        data = [float(self.cyl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]
        if ok:
            pw = self.cyl_p + rng.normal(0, 1e-3, 3)
            data += [float(x) for x in (np.linalg.inv(T3(self.q[:3])) @ np.r_[pw, 1.0])[:3]]
        else:
            data += [float('nan')] * 3
        data += [self.t, float(MK_YAW - self.q[2] + rng.normal(0, 0.01))]
        self.p_cyl.publish(Float64MultiArray(data=data))

    def dr_step(self):
        """替身抽屜：把手接觸＝TCP 在把手抓取位附近（分方向，見下）且手指命令低於接觸開度；連接後開度＝TCP 沿拉出方向位移（限位 0–0.22）；筆未被夾時隨抽屜。"""
        Tt = K.fk(self.q, 'link_tcp')
        if self.dr_att is not None:
            self.dr_q = min(max(float(np.dot(Tt[:3, 3], DRS.PULL)) - self.dr_att, 0.0), 0.22)
        if PUSH_STUB and self.dr_att is None and self.cyl_att is not None and self.dr_q > 0.0 and float(Tt[2, 2]) < -0.95:   # 12/26 晚 DR_PUSH_CLOSE：夾著筆、工具朝下，夾爪外殼（半寬 37.3 mm、下緣在 TCP 上 26.9 mm）頂住橫桿往櫃子推
            dv_ = np.asarray(Tt[:2, 3], float) - np.asarray(DRS.POSE[:2], float); pu_ = np.asarray(DRS.PULL[:2], float)
            p_, x_ = float(dv_ @ pu_), float(dv_ @ np.array([-pu_[1], pu_[0]]))
            if abs(x_) <= 0.10 and float(Tt[2, 3]) + 0.0269 <= 0.5125 + 0.009:   # 外殼下緣不高過橫桿中心 9 mm（再高就滑過去）
                q1_ = max(0.0, p_ - 0.0373 - 0.223)
                if q1_ < self.dr_q and self.dr_q - q1_ < 0.03:        # 一次只會推動一點點；跳很多＝手在橫桿內側上方，不算
                    if not getattr(self, '_pushing', False):
                        self._pushing = True; self.tail_log.append(dict(t=round(self.t, 3), what='drawer_push_contact', q_open=round(self.dr_q, 4), z_tcp=round(float(Tt[2, 3]), 4), x=round(x_, 4)))
                    self.dr_q = q1_
        d_ = Tt[:3, 3] - DRS.handle_T(self.dr_q)[:3, 3]; u_ = np.asarray(DRS.PULL, float); dp_ = float(d_ @ u_)   # 12/25：分方向判定（原本＝離抓取點 6 mm 的球）。
        # 沿橫桿 ±15 mm（26 mm 粗的橫桿是長的，偏一點照樣夾得到）；前後 −8～+6 mm（關抽屜故意再深 4 mm，Isaac 閉爪受控測試：再深 9 mm 才碰到指根）；上下 ±6 mm 不變。
        # 原本的球把「故意深 4 mm」也算誤差 ⇒ 27 趟第二次抓取的距離中位 5.3 mm、a9_C9_s1 6.2 與 bm3_K12c_s2 6.0 被判夾空（Isaac 不會）
        near = -0.008 <= dp_ <= 0.006 and abs(float(d_[2])) <= 0.006 and abs(float(np.cross([0.0, 0.0, 1.0], u_) @ d_)) <= 0.015
        self.dr_contact = (near or self.dr_att is not None) and self.fcmd_last < F_CONTACT_H   # 已理想連接（同 Isaac FixedJoint）⇒ 接觸維持（s62：拉動起始 TCP 下沉 2.3 mm 超出 6 mm 球而判脫手，Isaac 不會）
        if self.in_bin:                                               # 筆已入盒：只剩把手接觸（關抽屜時第二次夾）
            if self.dr_contact:
                self.fing = max(self.fing, F_CONTACT_H)
            self.ffor = (2.0, 2.0) if self.dr_contact else (0.0, 0.0)
        elif self.cyl_att is None:
            self.cyl_p = MK0 + self.dr_q * DRS.PULL                  # 筆未被夾：隨抽屜
            if self.dr_contact:
                self.fing = max(self.fing, F_CONTACT_H)
                self.ffor = (2.0, 2.0)
            else:
                a = np.array([math.cos(MK_YAW), math.sin(MK_YAW), 0.0])
                d = Tt[:3, 3] - self.cyl_p; al_ = float(d @ a); pp = float(np.linalg.norm(d - al_ * a))
                if self.fing <= F_CONTACT_M and pp <= 0.008 and abs(al_) <= 0.05:
                    self.cyl_att = np.linalg.inv(Tt) @ np.r_[self.cyl_p, 1.0]
                    self.tail_log.append(dict(t=round(self.t, 3), what='marker_attached', perp_mm=round(pp * 1e3, 2), along_mm=round(al_ * 1e3, 2)))
                else:
                    self.ffor = (0.0, 0.0)
        if self.cyl_att is not None:
            self.cyl_p = (Tt @ self.cyl_att)[:3]
            self.fing = max(self.fing, F_CONTACT_M)
            self.ffor = (2.0, 2.0) if self.fcmd_last < F_CONTACT_M else (0.0, 0.0)
        if self.dr_unb and self.n % 10 == 0:
            self.p_ack.publish(String(data=json.dumps(dict(what='drawer_unbound', n=int(self.n), req=getattr(self, 'dr_unb_req', None)))))

    def cyl_step(self):
        """替身夾持物理（簡化）：手指命令低於夾住開度時，TCP 對圓柱軸徑向 ≤6 mm、高度 ±5 cm ⇒ 夾住（接觸力 2 N、手指停在夾住開度）；夾住後圓柱跟 TCP。"""
        Tt = K.fk(self.q, 'link_tcp')
        if self.in_bin:
            self.ffor = (0.0, 0.0)
            return
        if self.cyl_att is None:
            rad = float(np.hypot(*(Tt[:2, 3] - self.cyl_p[:2]))); dz = abs(float(Tt[2, 3] - self.cyl_p[2]))
            if CYL_DEEP > 0.0:                                        # 12/26：手伸得比較深（PICK_CYL_DEPTH=0.007）時 TCP 本來就在圓柱軸後面 7 mm ⇒ 原規則（TCP 離軸 ≤6 mm）會把夾得更牢的判成沒夾到 ⇒ 沿手指方向多容許加深的量，左右照舊
                a_ = Tt[:2, 2] / max(float(np.hypot(*Tt[:2, 2])), 1e-9); d_ = Tt[:2, 3] - self.cyl_p[:2]; al_ = float(d_ @ a_)
                rad = float(np.hypot(float(d_ @ np.array([-a_[1], a_[0]])), min(max(al_ - CYL_DEEP, 0.0), al_) if al_ > 0 else al_))
            if self.fing <= F_CONTACT and rad <= 0.006 and dz <= 0.05:
                self.cyl_att = np.linalg.inv(Tt) @ np.r_[self.cyl_p, 1.0]
                self.tail_log.append(dict(t=round(self.t, 3), what='cyl_attached', rad_mm=round(rad * 1e3, 2), dz_mm=round(dz * 1e3, 2)))
        if self.cyl_att is not None:
            self.cyl_p = (Tt @ self.cyl_att)[:3]
            self.fing = max(self.fing, F_CONTACT)
            self.ffor = (2.0, 2.0) if self.fcmd_last < F_CONTACT else (0.0, 0.0)
        else:
            self.ffor = (0.0, 0.0)

    def hdl_obs(self):
        """把手合成觀測（替身）：5 Hz；抽屜關著、未連接、橫桿兩端與中心都在手腕相機視野 0.4–2.5 m ⇒ 抽屜原點與偏航（真值＋2 mm／0.3° 雜訊；Isaac 端為 handle_detect 實際深度偵測）。"""
        if self.t < self.t_next_hdl - 1e-9 or not DRAWER:
            return
        self.t_next_hdl = self.t + 0.2; self.hdl_seq += 1
        Ti = np.linalg.inv(K.fk(self.q, W0.OPT)); ok = self.dr_q < 0.01 and self.dr_att is None
        b = DRS.SPEC['drawer']['handle']['bar']; seen_, mid_ = float(b['length']), 0.0
        if HDL_NEAR:                                                  # 近距：看得到半根以上就算；桿心＝看得到那一截的中間（同實際偵測 ⇒ 沿桿方向會偏）
            dls_ = np.linspace(-b['length'] / 2, b['length'] / 2, 41); vis_ = []
            for dl in dls_:
                pc = (Ti @ np.r_[DRS.to_world(np.array(b['center'], float) + np.array([dl, 0.0, 0.0])), 1.0])[:3]
                if 0.10 <= pc[2] <= 2.5:
                    u, v = (Kc @ (pc / pc[2]))[:2]
                    if 5 < u < 635 and 5 < v < 475:
                        vis_.append(dl)
            seen_ = (max(vis_) - min(vis_)) if vis_ else 0.0; mid_ = 0.5 * (max(vis_) + min(vis_)) if vis_ else 0.0; ok = ok and seen_ >= 0.5 * b['length']
        for dl in (() if HDL_NEAR else (0.0, -b['length'] / 2 + 0.01, b['length'] / 2 - 0.01)):
            pc = (Ti @ np.r_[DRS.to_world(np.array(b['center'], float) + np.array([dl, 0.0, 0.0])), 1.0])[:3]
            if pc[2] < 0.4 or pc[2] > 2.5:
                ok = False; break
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                ok = False; break
        data = [float(self.hdl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]
        Td_ = self.T_ow() @ T3([float(DRS.POSE[0]), float(DRS.POSE[1]), DRS.YAW])       # 抽屜位姿換到里程座標（沒開里程誤差＝原值）
        y_ = math.atan2(Td_[1, 0], Td_[0, 0])
        data += ([float(Td_[0, 3]) + mid_ * math.cos(y_) + rng.normal(0, 0.002), float(Td_[1, 3]) + mid_ * math.sin(y_) + rng.normal(0, 0.002), y_ + rng.normal(0, math.radians(0.3))] if ok else [float('nan')] * 3) + [seen_]
        self.p_hdl.publish(Float64MultiArray(data=data))

    def leaf_obs(self):
        """門扇開度合成觀測（替身）：5 Hz；門扇中段兩點在手腕相機視野 0.4–3 m ⇒ 門角（真值＋0.3° 雜訊；Isaac 端為 door_leaf_detect 實際深度偵測）。"""
        if self.t < self.t_next_leaf - 1e-9:
            return
        self.t_next_leaf = self.t + 0.2; self.leaf_seq += 1
        Ti = np.linalg.inv(K.fk(self.q, W0.OPT)); ok = True
        u_ = np.array([math.cos(-self.phi), math.sin(-self.phi)])
        if LEAF_Z:                                                    # 12/26：實際偵測用高度 0.3–1.8 m 的點 ⇒ 兩個位置各只要有一個高度落在畫面裡（原：一定要看到 1.0 m 高 ⇒ 靠近門時一律看不到）
            for rr in (0.35, 0.75):
                pc = np.array([(Ti @ np.r_[rr * u_[0], rr * u_[1], z_, 1.0])[:3] for z_ in (0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6)]); pc = pc[(pc[:, 2] >= LEAF_NEAR) & (pc[:, 2] <= LEAF_FAR)]
                uv = (Kc @ (pc / pc[:, 2:]).T).T if len(pc) else np.zeros((0, 3))
                if not ((uv[:, 0] > LEAF_PX) & (uv[:, 0] < 640 - LEAF_PX) & (uv[:, 1] > 5) & (uv[:, 1] < 475)).any():
                    ok = False; break
        else:
            for rr in (0.35, 0.75):
                pc = (Ti @ np.r_[rr * u_[0], rr * u_[1], 1.0, 1.0])[:3]
                if pc[2] < LEAF_NEAR or pc[2] > LEAF_FAR:
                    ok = False; break
                uu, vv = (Kc @ (pc / pc[2]))[:2]
                if not (LEAF_PX < uu < 640 - LEAF_PX and 5 < vv < 475):
                    ok = False; break
        data = [float(self.leaf_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()], (self.phi - (float(self.bo()[2]) - float(self.q[2])) + rng.normal(0, math.radians(0.3))) if ok else float('nan')]
        self.p_leaf.publish(Float64MultiArray(data=data))

    def door_contact(self):
        """回程關門把手接觸（替身）：TCP 離門把橫桿中心（T_true 繞鉸鏈轉到目前門角）≤2 cm 且手指命令低於接觸開度 ⇒ 手指停 1.8 mm、兩指 2 N。"""
        Tt = K.fk(self.q, 'link_tcp')
        c_, s_ = math.cos(-(self.phi - phi0)), math.sin(-(self.phi - phi0))
        ph = np.array([[c_, -s_, 0.0], [s_, c_, 0.0], [0.0, 0.0, 1.0]]) @ T_true[:3, 3]
        if float(np.linalg.norm(Tt[:3, 3] - ph)) <= 0.02 and self.fcmd_last < 0.0018:
            self.fing = max(self.fing, 0.0018); self.ffor = (2.0, 2.0)

    def obs(self):
        if self.t < self.t_next_obs - 1e-9:
            return
        self.t_next_obs = self.t + 0.2; self.obs_seq += 1
        Ti = np.linalg.inv(K.fk(self.q, W0.OPT)); ok = True
        for X_ in (T_true[:3, 3], T_true[:3, 3] + T_true[:3, 0] * 0.1, T_true[:3, 3] - T_true[:3, 0] * 0.1):
            pc = (Ti @ np.r_[X_, 1.0])[:3]
            if pc[2] < 0.12 or pc[2] > 3.0:
                ok = False; break
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                ok = False; break
        data = [float(self.obs_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]
        if ok:
            Tn = T_true.copy(); Tn[:3, 3] += rng.normal(0, 1e-3, 3)
            data += [float(x) for x in (np.linalg.inv(T3(self.q[:3])) @ Tn).reshape(-1)]
        else:
            data += [float('nan')] * 16
        data.append(self.t)
        self.p_obs.publish(Float64MultiArray(data=data))

    def loop(self):
        n_steps = int(T_END / PHYS); self.w_all0 = self.w_prev = time.perf_counter()
        for k in range(n_steps):
            if self.abort or (self.end and self.t - self.t_end >= 1.0 if self.end and hasattr(self, 't_end') else False):
                break
            if self.end and not hasattr(self, 't_end'):
                self.t_end = self.t
            n = self.n
            post_ = self.n0 is not None and n >= self.n0
            if post_:                                                 # 先收到本拍放行，再發這一步的狀態（原速時的先後）
                self.sync.wait_release(n)
            kb_ = []
            for i_ in range(R_REM + 1):
                b_ = self.base_at(n + i_) if post_ else None
                if b_ is None:
                    b_ = np.asarray(self.pipe[i_ + 1][:3], float) if i_ + 1 < len(self.pipe) else np.zeros(3)   # 替身管線先移位再取值 ⇒ 本步套用＝移位前的第 1 筆
                kb_ += [float(x) for x in b_]
            self.p_d2.publish(Float64MultiArray(data=[float(n), self.t, *[float(x) for x in np.r_[self.bo(), self.q[3:]]], self.phi if getattr(self, 'dang', None) is None else self.dang.step(self.phi, K.fk(np.r_[self.bo(), self.q[3:9]], 'link_tcp')[:2, 3] if isinstance(self.bind, dict) else None, PHYS), self.fing, self.fing, *[float(x) for x in self.s], *[float(x) for x in np.concatenate(self.pipe)], *kb_, float(self.ffor[0]), float(self.ffor[1])]))
            if self.ex is not None:
                WSY.drain(self.ex)
            else:
                for _ in range(4):
                    rclpy.spin_once(self, timeout_sec=0.0)
            if self.sync.on:                                          # 等待模式：每步的目標牆鐘從上一步接續（落後不補步）
                tgt_w = self.w_prev + PHYS / self.sync.rate(RTF, self.n0 is not None)
            else:
                tgt_w = self.w0 + (self.t + PHYS) / RTF
            post = self.n0 is not None and n >= self.n0
            if not post:
                u_in = self.cmd if (self.t - self.cmd_t <= 0.5 and self.cmd_t >= 0) else np.zeros(3)
                ua_in = self.acmd if (self.t - self.acmd_t <= 0.2 and self.acmd_t >= 0) else np.zeros(6)
                self.pipe = self.pipe[1:] + [np.r_[u_in, ua_in]]
                ue = self.pipe[0]; self.s = self.s + PHYS * ue[3:]; tw, tgt = ue[:3], self.s
            else:                                                     # 同 Isaac 執行器：本地播放已核段／尾段；底盤＝放行排程（排程生效前排空在途管線）
                if n % 5 == self.n0 % 5:
                    self.sync.wait_seg(n)                              # 世界等控制器
                    while not any(sg[0] == n for sg in self.segs) and time.perf_counter() < tgt_w:
                        rclpy.spin_once(self, timeout_sec=0.001)
                ent, src_ = None, None
                for sg in reversed(self.segs):
                    n0_, arm_, fg_, tl_ = sg
                    if n0_ > n:
                        continue                                      # 提前下發、尚未開始的段
                    if n0_ <= n < n0_ + len(arm_):
                        ent, src_ = (arm_[n - n0_], fg_[n - n0_]), 'seg'
                    elif n0_ + len(arm_) <= n < n0_ + len(arm_) + len(tl_):
                        ent, src_ = (tl_[n - n0_ - len(arm_)], np.nan), 'tail'
                    elif n >= n0_ + len(arm_) + len(tl_) and len(tl_):
                        ent, src_ = (tl_[-1], np.nan), 'tail_end'
                    break
                if ent is None:
                    self.stat['no_segment'] += 1; self.abort = 'd2_no_valid_segment'; break
                self.stat[src_] += 1
                if src_ == 'tail' and len(self.tail_log) < 60:
                    self.tail_log.append(dict(n=n, t=round(self.t, 3), segs=[sg[0] for sg in self.segs], behind_ms=round((time.perf_counter() - tgt_w) * 1e3, 1)))
                tgt = np.asarray(ent[0], float); self.s = tgt.copy()
                self.pipe = self.pipe[1:] + [np.zeros(9)]; pe_ = self.pipe[0]
                b_ = self.base_at(n); tw = np.asarray(b_ if b_ is not None else pe_[:3], float)
                if src_ == 'tail_end' and float(np.abs(tw).max()) > 1e-3 and not (self.end and END_AT):   # B1 段落評估：世界節點在行駛中依事件收尾 ⇒ 收尾後尾段播完底盤仍有速度是預期（不算中止）
                    self.abort = 'd2_tail_end_base_nonzero'; break
                if np.isfinite(ent[1]) and not isinstance(self.bind, dict):   # 綁定中保持鎖存開度（同 Isaac 執行器）；解綁後照命令
                    self.fing = float(ent[1]); self.fcmd_last = float(ent[1])
            if self.bind == 'pending':
                p_ = K.fk(self.q, 'link_tcp')[:3, 3]; self.bind = dict(ang=math.atan2(p_[1], p_[0]), phi=self.phi, f_hold=self.fing)
                self.tail_log.append(dict(t=round(self.t, 3), what='finger_hold_latched', finger=self.fing))
            cs, sn = math.cos(self.q[2]), math.sin(self.q[2])
            self.q[:3] += PHYS * np.array([cs * tw[0] - sn * tw[1], sn * tw[0] + cs * tw[1], tw[2]])
            if ODO:
                self.odo_step(tw)
                if ARC_PHYS and isinstance(self.bind, dict):          # 12/27：門把是硬的，手離門軸的真實距離不會變 ⇒ 把真的底盤推回去（替身原本沒有這個限制，里程有誤差時會看不出問題）；里程計也量得到這一小段
                    p_ = K.fk(self.q, 'link_tcp')[:2, 3]; r_ = float(np.hypot(*p_)); r0_ = self.bind.setdefault('r_true', r_); dv_ = p_ * (r0_ / r_ - 1.0); self.arc_push = max(getattr(self, 'arc_push', 0.0), abs(r0_ - r_)); self.arc_sum = getattr(self, 'arc_sum', 0.0) + abs(r0_ - r_)
                    self.q[:2] += dv_; c1, s1 = math.cos(self.qo[2] - self.q[2]), math.sin(self.qo[2] - self.q[2]); self.qo[:2] += np.array([c1 * dv_[0] - s1 * dv_[1], s1 * dv_[0] + c1 * dv_[1]])
                if ARC_PHYS and DRAWER and self.dr_att is not None:      # 12/30：抽屜只會沿滑軌動 ⇒ 手的左右位置真的不會變，把真的底盤推回去（替身原本沒有這個限制，里程有誤差時看不出拉抽屜的問題）；里程計也量得到這一小段
                    p_ = K.fk(self.q, 'link_tcp')[:2, 3]; u_ = np.asarray(DRS.PULL, float)[:2]; n_ = np.array([-u_[1], u_[0]]) / np.hypot(*u_)
                    if getattr(self, '_ln0', None) is None: self._ln0 = float(p_ @ n_)
                    dv_ = -(float(p_ @ n_) - self._ln0) * n_; self.q[:2] += dv_; c1, s1 = math.cos(self.qo[2] - self.q[2]), math.sin(self.qo[2] - self.q[2]); self.qo[:2] += np.array([c1 * dv_[0] - s1 * dv_[1], s1 * dv_[0] + c1 * dv_[1]])
                else:
                    self._ln0 = None
                if LASER is not None:
                    ln_ = LASER.LINE and self.dr_att is not None; LASER.hold = isinstance(self.bind, dict) or self.dr_att is not None or sys.modules['odo_laser'].closing(self.t, self.fcmd_last < 0.0088, self.cyl_att is not None); self.ql = LASER.step(self.qo, PHYS, hand=K.fk(np.r_[0.0, 0.0, 0.0, self.q[3:9]], 'link_tcp')[:2, 3] if (isinstance(self.bind, dict) or ln_) else None, line=np.asarray(DRS.PULL, float)[:2] if ln_ else None)   # LASER_LINE：抓著抽屜時用滑軌定位
                if self.n % 5 == 0:
                    self.odo_log.append([round(self.t, 3), *[round(float(x_), 5) for x_ in self.q[:3]], *[round(float(x_), 5) for x_ in self.bo()]])
            xb_ = XBIAS * min(max((self.t - XBIAS_T0) / XBIAS_RAMP, 0.0), 1.0) if XBIAS is not None else 0.0   # 外生偏差（替身核對用：模擬 Isaac 重力下垂比模型大；接近開始前後緩升）
            self.q[3:] = self.q[3:] + al * dead(tgt - self.q[3:] + dq(self.q) + xb_)
            if isinstance(self.bind, dict):
                p_ = K.fk(self.q, 'link_tcp')[:3, 3]; d_ = (math.atan2(p_[1], p_[0]) - self.bind['ang'] + math.pi) % (2 * math.pi) - math.pi
                self.phi = self.bind['phi'] - d_
            if self.door_close and isinstance(self.bind, dict) and self.n % 10 == 0:
                self.p_ack.publish(String(data=json.dumps(dict(what='door_bound', n=int(self.n)))))
            if self.bind == 'released' and self.n % 10 == 0:
                self.p_ack.publish(String(data=json.dumps(dict(what='unbound', n=int(self.n), req=getattr(self, 'unbind_req', None)))))
            if WALKERS:
                import walkers as WK_
                WK_.crowd_step(self.t, self.q[:2], _OB['walkers'])          # 同 Isaac：各自進度、讓路
            if WALKERS and self.n % 5 == 0:                           # 底盤碰到行人 ⇒ 中止（同 Isaac 底盤接觸）
                for w_ in _OB['walkers']:
                    pw_ = WK_.crowd_pos(w_, self.t)
                    if float(np.hypot(*(self.q[:2] - pw_))) < 0.30 + float(w_['radius']):
                        self.abort = 'walker_collision:' + w_['name']; self.tail_log.append(dict(t=round(self.t, 3), what='walker_collision', who=w_['name']))
                    elif float(np.hypot(*(self.q[:2] - pw_))) < 0.30 + float(w_['radius']) + 0.40:   # 手臂連桿碰行人（第二十一趟 Isaac：收臂夾爪伸出底盤圓外被行人撞 43 N）
                        for ln_ in ('link3', 'link4', 'link5', 'link6', 'link_eef', 'link_tcp'):
                            pl_ = K.fk(self.q, ln_)[:3, 3]
                            if float(np.hypot(*(pl_[:2] - pw_))) < float(w_['radius']) + 0.04 and pl_[2] < float(w_['height']):
                                self.abort = 'walker_arm_contact:' + w_['name'] + ':' + ln_; self.tail_log.append(dict(t=round(self.t, 3), what='walker_arm_contact', who=w_['name'], link=ln_)); break
            if DRAWER and self.stage == 'drawer':
                self.dr_step()
                self.mk_obs()
                self.hdl_obs()
            else:
                self.cyl_step()
                self.cyl_obs()
            self.leaf_obs()                                           # 門扇開度觀測（回程關門）
            if self.door_close:
                self.door_contact()
            if not isinstance(self.bind, dict):
                self.obs()                                            # 綁定前持續合成觀察（同 Isaac 端偵測持續運作）
            if post and (n - self.n0) % 5 == 0:                       # 防護層在下一步的時鐘取樣（交權時對齊的相位）
                self.sync.wait_chain(n)
            self.t = round(self.t + PHYS, 10); self.n += 1
            ck = Clock(); ck.clock = self.stamp(); self.p_clock.publish(ck)
            if self.n % 2 == 0:
                m = Odometry(); m.header.stamp = self.stamp(); m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'
                qo_ = self.bo(); m.pose.pose.position.x, m.pose.pose.position.y = float(qo_[0]), float(qo_[1])
                m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(qo_[2] / 2), math.sin(qo_[2] / 2)
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = (float(x) for x in tw)
                self.p_odom.publish(m)
                js = JointState(); js.header.stamp = self.stamp(); js.name = WN.ARM + ['finger_joint1', 'finger_joint2']
                js.position = [float(x) for x in self.q[3:]] + [self.fing, self.fing]; self.p_js.publish(js)
                s_end = self.s + PHYS * sum(p_[3:] for p_ in self.pipe)
                self.p_truth.publish(Float64MultiArray(data=[self.t, *[float(x) for x in np.r_[self.bo(), self.q[3:]]], *[float(x) for x in self.s], *[float(x) for x in s_end], *[float(x) for x in np.concatenate(self.pipe)]]))
                self.p_xs.publish(String(data='run'))
            if self.n % 10 == 0:
                cy, sy = math.cos(self.q[2]), math.sin(self.q[2])
                pl = self.q[:2] + np.array([cy * self.lidar_xy[0] - sy * self.lidar_xy[1], sy * self.lidar_xy[0] + cy * self.lidar_xy[1]])
                r = leaf_cast(pl, self.q[2], self.phi, WN.ray_cast(pl, self.q[2], self.boxes))
                if WALKERS:                                           # 行人（同 Isaac：共用 walkers.walker_pos）
                    import walkers as WK_
                    angs = [self.q[2] + WN.SCAN_MIN + i_ * WN.SCAN_INC for i_ in range(len(r))]
                    r = WK_.cast_circles(pl, angs, r, [(WK_.crowd_pos(w_, self.t), float(w_['radius'])) for w_ in _OB['walkers']])
                m = LaserScan(); m.header.stamp = self.stamp(); m.header.frame_id = 'lidar_link'
                m.angle_min, m.angle_max, m.angle_increment = WN.SCAN_MIN, WN.SCAN_MAX, WN.SCAN_INC
                m.range_min, m.range_max = WN.RANGE_MIN, WN.RANGE_MAX
                m.ranges = [float(x) for x in r]; self.p_scan.publish(m)
                if LASER is not None:
                    LASER.scan(r)
            self.rows.append([self.t, *self.q, self.phi, *tw, float(post), float(isinstance(self.bind, dict)), float(self.fing), *[float(x) for x in self.cyl_p], float(self.cyl_att is not None), float(self.dr_q) if DRAWER else 0.0])
            now = time.perf_counter()
            if now < tgt_w:
                time.sleep(tgt_w - now)
            self.w_prev = max(now, tgt_w)
        json.dump(dict(odo=dict(cfg=ODO, e=[float(x_) for x_ in self.odo_e], arc_push=getattr(self, 'arc_push', None), arc_sum=getattr(self, 'arc_sum', None), log=self.odo_log) if ODO else None, bin_objs=self.bin_objs, stage=self.stage, cyl=dict(xy0=CYL_XY.tolist(), seed=CYL_SEED, z0=CYL_Z0, end=self.cyl_p.tolist(), attached=self.cyl_att is not None),
                       drawer=dict(q_end=self.dr_q, marker0=MK0.tolist(), marker_end=self.cyl_p.tolist(), marker_attached=self.cyl_att is not None) if DRAWER else None, tail_log=self.tail_log, stat=self.stat, wait_ctrl=self.sync.report(), wall_s=round(time.perf_counter() - self.w_all0, 1), n0=self.n0, abort=self.abort, end=self.end, phi_end_deg=math.degrees(self.phi)), open(OUT + '_stub.json', 'w'), indent=1)
        np.savez_compressed(OUT + '_stub.npz', rows=np.array(self.rows, float))


def main():
    rclpy.init()
    s = Stub()
    print('[stub] ready', flush=True)
    try:
        s.loop()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
