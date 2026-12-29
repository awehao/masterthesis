#!/usr/bin/env python3
"""D2 ROS 乾跑世界節點（Codex 20261117_113330：近距參考更新→連續接近→D2 移動中交權→閉爪／確認→綁定→開門，同一條鏈）。不起 Isaac。
受控對象＝運動學替身（同 door_ahead_case 的受控對象模型：底盤照放行命令積分、手臂設定點積分＋一階關節＋偏置 dq）；碰觸／抓持力學、門＝理想綁定替身（照實揭露）。
  approach：命令來自外部——底盤＝安全鏈放行的 /cmd_vel、手臂＝監督節點的 /far/arm_cmd（速率），都經 8 步在途管線（同 Isaac 執行器）。
            發 /clock、/odom_raw、/joint_states、/scan_raw（含門扇）、/far/truth（t、q9、設定點、在途末端設定點、8×9 管線）、/far/handle_obs（合成：把手真值＋雜訊，只在相機幾何可見時有效）。
  交權（/far/handover，JSON：n_h、插入承接剖面、實際採用的把手參考與其來源時間／版本）：
    n_h−NPH 步：以自身真狀態前推到 n_h 的預測（現有管線＋保持目前放行底盤命令與手臂命令）建 D2 封包（設定點、管線、上一命令、偏置），
                送工作程序建抓持控制器（hold 0、插入＝承接剖面五次多項式）並算接手拍第一段＋尾段；同時依預測 READY 狀態送開門首段規劃（背景程序）。
    n_h 步：實際管線／設定點與預測比對（容差見 TOL）＋第一段準時附尾段 ⇒ 原子切換（之後同 D1：提前一拍、安全鏈放行核對、尾段）；否則 nack（記錄、交還監督節點）。
  首段結果到達 ⇒ 下一拍快照附帶改綁（工作程序內建輔助最佳化器）；抓持控制器閉爪閘門以首段可用為前提。
    python3 world_d2_node.py OUT_PREFIX T_END_S"""
import json
import math
import os
import sys
import time
import faulthandler as _fh, signal as _sig
_fh.register(_sig.SIGUSR1, all_threads=True)                           # 診斷：kill -USR1 印所有執行緒堆疊（11/23 交接卡死；ptrace 受限無法附掛）

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
OUT, T_END = sys.argv[1], float(sys.argv[2])
os.environ.setdefault('FAKE_LOCK', '1')
os.environ.setdefault('AHEAD_PRE_K2', '0')                           # D2：抓持起點的續段預請求依的是交權前的首段 ⇒ 關閉，交接後才請求
ROS_PRE = ('rclpy', 'std_msgs', 'geometry_msgs', 'nav_msgs', 'sensor_msgs', 'tf2_msgs', 'tf2_ros', 'rosgraph_msgs', 'builtin_interfaces', 'rcl_interfaces', 'rosidl_runtime_py')
_snap = {k_: v_ for k_, v_ in sys.modules.items() if k_.split('.')[0] in ROS_PRE}
import numpy as np                                                   # noqa: E402
from door_ahead_case import *                                       # noqa: E402,F401,F403
import door_ahead_case as CASE                                       # noqa: E402
import door_ahead_exec as AE                                         # noqa: E402
import far_chain_align as FCA                                        # noqa: E402
import door_p2_planner_server as PS                                  # noqa: E402
import wrist_v0_capture as W0                                        # noqa: E402
FSP = PS.PlannerServer()                                             # D2 首段規劃程序（背景）
FS_LEAD = float(os.environ.get('D2_FS_LEAD', '1.5'))
PARK_STRICT_W = os.environ.get('PARK_STRICT', '0') == '1'          # 嚴格停車（Howard 11/25）：門把接近的手臂時程自底盤到站停穩才起算 ⇒ 首段規劃改在同一時刻重排（同 door_motm_grasp_ctrl._park_door 判準）
PARK_DOOR_T = float(os.environ.get('PARK_DOOR_T', '5.0'))            # 停穩後門把接近時程（≈移動中組典型：T 5.0、T_b＝T−0.8、抓取線 1.5 s、保持 0.3 s）
PARK_TOL_M_W, PARK_TOL_YAW_W = float(os.environ.get('PARK_TOL_M', '0.03')), float(os.environ.get('PARK_TOL_YAW', '0.05'))
PARK_SETTLE_S_W, PARK_WAIT_MAX_S_W = float(os.environ.get('PARK_SETTLE_S', '0.3')), float(os.environ.get('PARK_WAIT_MAX_S', '12.0'))
FS_PRED_GOAL = os.environ.get('D2_FS_PRED_GOAL', '1') == '1'         # 首段預測底盤＝接近封包的抓取底盤位（停止）
FS_RETRY_LEAD = float(os.environ.get('D2_FS_RETRY_LEAD', '0.5'))
SKIP_SAME_N = os.environ.get('D2_SKIP_SAME_N', '0') == '1'           # 12/28：同一步狀態重複送來就略過；預設關＝原行為
FS_ASYNC_IK = os.environ.get('D2_FS_ASYNC_IK', '0') == '1'           # 12/14 求解過長：首段預測 IK 在規劃程序算（主迴圈不同步卡住）；預設關＝原路徑
SEG_AT = os.environ.get('D2_START_AT', '')                           # 12/15 後續研究 B1：'table'＝茶几段起點（穿門後客廳、臂已收、門已開；起點交權直接建穿門控制器的行駛段）；空＝原本（從門開始）
END_AT = os.environ.get('D2_END_AT', '')                             # 12/15 B1：控制事件名（如 pick_stowed）一出現就收尾（段落評估）；空＝原本
FS_RETRY_MAX = int(os.environ.get('D2_FS_RETRY_MAX', '3'))   # 首段重送：預計結果可用所需模擬時間（RTF 0.2 下規劃約 1 s 牆鐘＝0.2 s 模擬，留餘量）
R_REM = int(os.environ.get('D2_R_REM', str(D_STEPS - NPH)))   # 放行收到後到執行器套用的剩餘延遲（步）：總延遲 D＝安全鏈一個 GUARD 週期（NPH）＋剩餘
WAIT_CTRL_S = float(os.environ.get('D2_WAIT_CTRL', '0') or 0)   # 12/26 模擬加速（Howard「一次模擬都要超久」）：>0 ⇒ 拍首結果還沒到時，模擬世界停下來等控制器（牆鐘上限秒數），不判晚到；0＝原本（物理照牆鐘走、沒到就播停止尾段）
REL_EXEC = os.environ.get('D2_REL_EXEC', '1') == '1'          # B（Codex 150510）：執行與預測用安全鏈實際放行值
ISAAC = os.environ.get('D2_PLANT', 'fake') == 'isaac'   # Isaac 模式：受控對象＝Isaac 執行器（每步收 /d2/state、發 /d2/out）；本節點不積分、不發時鐘／odom／掃描／觀察
ISAAC_TOL = dict(base=0.02, arm=0.05, s=1e-3, q=5e-3)          # Isaac 交權承接容差（實測對模型預測；交權後實際放行照實進管線）
LENIENT = os.environ.get('D2_LENIENT', '0') == '1'
D2_PHASE_ALIGN = os.environ.get('D2_PHASE_ALIGN', '1') == '1'
TOL = dict(base=float(os.environ.get('D2_TOL_BASE', '2e-3')), arm=1e-9)   # 交權時實際管線對預測的容差（底盤 m/s、rad/s；手臂命令須逐值相同）
door.pre_k2 = False


def d2_builder(pk):
    """工作程序內：以 D2 封包建抓持控制器（不從預抓位重來：hold 0、插入承接剖面）；首段先標不可用，結果到達後隨快照改綁。"""
    T_ref = np.asarray(pk['T_ref'], float)
    t_rel = float(pk['t_obs_rel'])
    ver = int(pk['ref_ver'])
    est = lambda t, _T=T_ref, _v=ver, _r=t_rel: (_T.copy(), _v, _r)  # noqa: E731  實際採用參考（原始來源時間戳，交權後不更新）
    c = G.MovingGraspCtrl(ident, est, d_world, V, tuple(pk['win']), np.asarray(pk['s'], float), [np.asarray(u_, float) for u_ in pk['pipe']], np.asarray(pk['u_last'], float), np.asarray(pk['u_prev'], float),
                          np.asarray(pk['off_static'], float), sched=dict(hold_s=0.0, ins_s=float(pk['ins']['T'])), pool=SHARED, fastkin=True, deadline_ms=DL_MS, fric_ff=FRIC_FF, lock_budget_fn=lock_budget)
    c.ins_prof = dict(s0=pk['ins']['s0'], v0=pk['ins']['v0'], a0=pk['ins']['a0'])
    if pk.get('unified'):                                            # 單一控制器：起點即命令擁有者；導航期（HOLD）手臂保持，接近開始由快照觸發
        c.unified, c.ins_prof, c.app_prof = True, None, None
        c.nav_in = pk.get('nav_in0')
        c.sched['hold_s'] = 1e9
        c.w_post = float(os.environ.get('D2_W_POST', '2.0'))
    if pk.get('app') is not None:                                    # 進走廊即交權：接近剖面（TCP 由交權當下的底盤相對位姿混接到抓取線；命令由 W-GMPC 解）
        c.app_prof, c.ins_prof = dict(pk['app']), None
        c.app_prof.setdefault('t_settle', float(os.environ.get('D2_T_SETTLE', '1.0')))
        c.w_post = float(os.environ.get('D2_W_POST', '2.0'))
    c.wgmpc = os.environ.get('D2_WGMPC', '1') == '1'                 # 抓持段命令由 gmpc_wb 全身問題產生（主線修正；0＝原 IK 律）
    c.close_gate = gate
    if LENIENT and c.lock_budget_fn is not None:                     # 寬鬆模式：鎖定預算超界只記錄（ok_strict），不擋閉爪（c35：5.22 mm 對 5 mm）
        _lb = c.lock_budget_fn
        def _lb_lenient(t, q9, ep, er, _f=_lb):
            r_ = dict(_f(t, q9, ep, er)); r_['ok_strict'] = r_['ok']; r_['ok'] = True
            return r_
        c.lock_budget_fn = _lb_lenient
    c.multi_geom = os.environ.get('GRASP_MULTI_GEOM', '1') == '1'
    c.tail_cert_mode = os.environ.get('GRASP_TAIL_CERT', '1') == '1'
    door.first.clear(); door.first.update(ok=False, t_avail=1e9, o=None, T_plan=T_ref, T_HE_pred=None, x_pred=None, t_ready_pred=None, req=None)
    if SEG_AT == 'table' and pk.get('unified') and pk.get('seg_q') is not None:
        return seg_table_ctrl(c, pk)
    return c


def seg_table_ctrl(c, pk):
    """B1 茶几段起點：以起點交權的單一控制器（求解器以導航設定建、計算池、設定點、管線）建穿門控制器，直接進行駛段（DRIVE）。
    門已開、未綁定（門扇角＝交權時實測）；把手綁定位姿用場景真值 T_true（只給門扇淨空用）；手指已張開。之後與完整任務同一條路：監督送取物封包 ⇒ 換取物控制器。"""
    import types
    import door_pass_ctrl as DP
    q_h, phi_h = np.asarray(pk['seg_q'], float), float(pk['seg_phi'])
    Tw_ = np.asarray(T_true, float)
    src = types.SimpleNamespace(mpc=c.shared_mpc(), cfg=c.cfg, s=c.s, pipe=c.pipe, u_prev=c.u_prev, u_last=c.u_last, lim_lo=c.lim_lo, lim_hi=c.lim_hi, nav_in=c.nav_in,
                                bias_obs=None, T_WH_bind=Tw_, _pool=getattr(c, '_pool', None), T_HE=None, handle_T=lambda ph, _T=Tw_: DP.W.handle_pose(_T, ph))
    p = DP.DoorPassCtrl(src, 0.0, q_h, phi_h)
    p.unbound, p.finger_cmd, p.finger_meas = True, DP.FINGER_OPEN, (DP.FINGER_OPEN, DP.FINGER_OPEN)
    DP.W.FINGER_Q = DP.FINGER_OPEN                                   # 同穿門段 FINGERS 完成時（手指張開的淨空幾何）
    p.cfg_src = getattr(c, 'cfg_src', None)
    p._goto('DRIVE', seg_start='table', base=[round(float(x), 4) for x in q_h[:3]], phi_deg=round(math.degrees(phi_h), 2))
    p.seg_mode = 'pass'                                               # 工作程序建好後的模式（door_ahead_exec：沒有此屬性＝grasp）
    return p


if os.environ.get('ARM_AVOID', '0') == '1':                          # （12/14 更正：須在下方 fork 控制工作程序之前安裝，否則只包到主程序、工作程序不受影響）後續研究 A：手臂動態避障（arm_avoid/arm_obst.py 包裝 GMPC.solve）；未設＝不匯入、行為與原本相同
    from arm_avoid import arm_obst as _AA                            # noqa: E402
    _AA.install()
if os.environ.get('B_W') or os.environ.get('B_W_POLICY') or os.environ.get('RL_LOG') or os.environ.get('RL_POLICY') or os.environ.get('RL4') == '1':            # 後續研究 B：W-GMPC 權重倍率（B_W 固定、B_W_POLICY 依段落）（b_weight/weights.py 包裝 GMPC.solve；fork 前安裝）；未設＝不匯入、行為與原本相同
    from b_weight import weights as _BW                              # noqa: E402
    _BW.install()
if os.environ.get('SOLVE_CAPTURE'):                                   # 後續研究（求解過長）：擷取全身求解呼叫供離線重播（solve_speed/capture.py）；未設＝不匯入
    from solve_speed import capture as _SC                           # noqa: E402
    _SC.install()


runner = AE.AheadRunner(None, G.S, NPH, deadline_ms=DL_MS, phi0=phi_b, late_ticks=LATE, door=door, builder=d2_builder)   # 最後一個 fork
if WAIT_CTRL_S > 0:
    runner.deadline_ms = max(runner.deadline_ms, WAIT_CTRL_S * 1e3)   # 只放寬「來回多久算晚到」；控制器自己的計算預算（DL_MS）不變
for k_ in [k_ for k_ in sys.modules if k_.split('.')[0] in ROS_PRE and k_ not in _snap]:
    sys.modules.pop(k_, None)
sys.modules.update(_snap)
import rclpy                                                         # noqa: E402
from geometry_msgs.msg import Twist                                  # noqa: E402
from nav_msgs.msg import Odometry                                    # noqa: E402
from rclpy.node import Node                                          # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy                  # noqa: E402
from rosgraph_msgs.msg import Clock                                  # noqa: E402
from sensor_msgs.msg import JointState, LaserScan                    # noqa: E402
from std_msgs.msg import Float64MultiArray, String                   # noqa: E402
sys.path.insert(0, os.path.join(HERE, 'far_dry'))
import world_node as WN                                              # noqa: E402
sys.path.insert(0, os.path.join(HERE, 'motm_dry'))
from world_ahead_node import leaf_cast                               # noqa: E402

START = np.array([float(x) for x in os.environ.get('D2_START', '1.5,-2.8,1.5708,-0.0128,-0.0519,0.086,0.0116,-1.6249,-0.0018').split(',')], float)
RTF = float(os.environ.get('D2_RTF', '0.3'))
PACE = {}                                                            # Howard 11/24「試試看能不能到 RTF 1」：依控制模式／階段要求 Isaac 改目標 RTF（D2_PACE='open=0.6,grasp:CONFIRM=0.6'；預設空＝不變）
for _it in os.environ.get('D2_PACE', '').split(','):
    if '=' in _it:
        PACE[_it.split('=')[0].strip()] = float(_it.split('=')[1])
OBS_NOISE = (float(os.environ.get('D2_OBS_NOISE_MM', '1.0')) * 1e-3, math.radians(float(os.environ.get('D2_OBS_NOISE_DEG', '0.2'))))
Kc = np.array([[465.6028747558594, 0.0, 320.0], [0.0, 465.60284423828125, 240.0], [0.0, 0.0, 1.0]])
W_ = P2.WB
rng = np.random.default_rng(20261117)


def T3(p):
    c_, s_ = math.cos(p[2]), math.sin(p[2])
    T = np.eye(4); T[:2, :2] = [[c_, -s_], [s_, c_]]; T[:2, 3] = p[:2]
    return T


LASER_ODO = os.environ.get('D2_LASER_ODO', '0') == '1'
STILL_B = 0.03 if LASER_ODO else 0.003                                    # 12/30 起點交權前判「車停著」的速率門檻：光達修正讓靜止時的估計位置每秒抖約 5 mm，用 0.003 會判成在動、不等第一筆計算（第 1259、1261 趟沒接上）

class WorldD2(Node):
    def __init__(self):
        super().__init__('motm_d2_world')
        gm = json.load(open(os.path.join(HERE, 'far_dry', 'geom.json')))
        self.lidar_xy, self.lidar_z = np.array(gm['lidar_xy'], float), float(gm['lidar_z'])
        self.boxes, _, _ = WN.load_boxes(self.lidar_z)
        self.q = START.copy()
        self.s = self.q[3:] - dq(self.q)                              # 起點靜止：設定點＝關節−偏置（同受控對象模型）
        self.pipe = [np.zeros(9) for _ in range(D_STEPS)]
        self.phi = phi_b
        self.t, self.n = 0.0, 0
        self.stage = 'approach'                                      # approach → prep → run → hold → end
        self.cmd, self.cmd_t, self.acmd, self.acmd_t = np.zeros(3), -1.0, np.zeros(6), -1.0
        self.rx_steps, self.rx_log = [], []
        self.my_props, self.bsched, self.n_rel_late, self.rel_dev_max, self.rel_dev_log = [], [], 0, 0.0, []   # B：提案（步、生效步、已放行）、放行排程（生效步、值、前值）
        self.ca, self.n0, self.bindinfo, self.hold, self.last_arm = None, None, None, None, None
        self.tail_props, self.tail_k0 = None, None
        self.ho, self.prep, self.fs = None, None, None
        self.meta = dict(scope='D2 ROS 乾跑：近距參考更新→連續接近→D2 交權→閉爪／確認→綁定→開門；受控對象運動學替身、合成觀察（把手真值＋雜訊、幾何可見才有效）、理想綁定', events=[], rtf_target=RTF,
                         obs_noise=dict(pos_mm=OBS_NOISE[0] * 1e3, deg=math.degrees(OBS_NOISE[1])), tol=TOL)
        self.rows, self.late_steps, self.w0 = [], 0, None
        if SEG_AT or END_AT:                                         # B1 段落評估設定（評分用）
            self.meta['seg'] = dict(start_at=SEG_AT, end_at=END_AT, walker_t0=os.environ.get('D2_WALKER_T0'), cyl_seed=os.environ.get('CYL_SEED'), start=START.tolist(), b_w=os.environ.get('B_W'), b_w_policy=os.environ.get('B_W_POLICY'), b_w_once=os.environ.get('B_W_ONCE'), rl=dict(policy=os.environ.get('RL_POLICY'), log=os.environ.get('RL_LOG'), base=os.environ.get('RL_BASE'), det=os.environ.get('RL_DET'), seed=os.environ.get('RL_SEED'), every=os.environ.get('RL_EVERY')) if (os.environ.get('RL_LOG') or os.environ.get('RL_POLICY')) else None,
                                    walkers=os.environ.get('D2_WALKERS'), walker_speed_scale=os.environ.get('D2_WALKER_SPEED_SCALE'), scene=os.environ.get('M8_SCENE_REG'))
        self.aborted = None
        self.obs_seq, self.t_next_obs = 0, 0.0
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.p_clock = self.create_publisher(Clock, '/clock', 10)
        self.p_scan = self.create_publisher(LaserScan, '/scan_raw', be)
        self.p_odom = self.create_publisher(Odometry, '/odom_raw', 10)
        self.p_js = self.create_publisher(JointState, '/joint_states', 10)
        self.p_grasp = self.create_publisher(Twist, '/cmd_vel_grasp', 10)
        self.p_xs = self.create_publisher(String, '/far/exec_state', 10)
        self.p_truth = self.create_publisher(Float64MultiArray, '/far/truth', 10)
        self.p_obs = self.create_publisher(Float64MultiArray, '/far/handle_obs', 10)
        self.create_subscription(Twist, '/cmd_vel', self._rel, 20)
        self.create_subscription(Float64MultiArray, '/far/arm_cmd', self._acmd, 10)
        self.create_subscription(String, '/far/handover', self._ho, 10)
        self.nav_in, self.nav_in_t, self.nav_cfg = None, -9.0, None
        self.create_subscription(String, '/task/nav_solve_in', self._nav_in_cb, 10)
        self.create_subscription(String, '/far/abort', lambda m: self.abort('supervisor_abort', detail=m.data[:200]), 10)
        if ISAAC:
            self.p_out = self.create_publisher(Float64MultiArray, '/d2/out', 20)
            self.p_seg = self.create_publisher(Float64MultiArray, '/d2/seg', 20)
            self.p_ctl = self.create_publisher(String, '/d2/ctl', 10)
            self.create_subscription(Float64MultiArray, '/d2/state', self._isaac_state, 20)
            self.create_subscription(String, '/d2/ack', self._d2_ack, 20)
            self.fing = None
        else:
            self.timer = self.create_timer(WN.DT / RTF, self.step)

    def ev(self, what, **kw):
        e = dict(t=round(self.t, 3), n=self.n, what=what, **kw)
        self.meta['events'].append(e)
        print('[d2w]', json.dumps(e, ensure_ascii=False, default=str)[:500], flush=True)
        try:
            self.p_xs.publish(String(data=json.dumps(dict(what=what, t=round(self.t, 3), stage=self.stage, **{k_: kw[k_] for k_ in ('q_open', 'base_end', 'phi_end_deg', 'phi_deg', 'phase') if k_ in kw}), default=str)))   # 抽屜開度估計、開門結束構型（回程關門）隨事件轉發
        except Exception:                                             # noqa: BLE001
            pass

    def _rel(self, m):
        v = np.array([m.linear.x, m.linear.y, m.angular.z])
        self.rx_steps.append(self.n); self.rx_log.append((self.n, *v))
        self.cmd, self.cmd_t = v, self.t
        if self.ca is not None:
            self.ca.on_release(self.n, v)
        self.flush_prop()                                            # 等待模式：取樣已完成 ⇒ 送出本拍新提案
        if REL_EXEC and self.stage in ('run', 'hold'):              # B（Codex 153710）：依放行流實際收件順序＋固定剩餘執行器延遲 R_REM 生效，不以數值猜對應提案
            k0 = self.n + R_REM
            if self.bsched and self.bsched[-1][0] >= k0:
                self.bsched[-1] = (self.bsched[-1][0], v.copy(), self.bsched[-1][2])   # 同一生效步多筆：取最後收到者
            else:
                vp_ = self.base_at(k0 - 1)
                self.bsched.append((k0, v.copy(), vp_ if vp_ is not None else v.copy()))

    def base_at(self, n):
        """B：步 n 實際套用的底盤命令＝最近一筆已生效放行值，自生效步起拍內斜坡（同控制器 ramp_cmd 語意）；無排程 ⇒ None。"""
        e = None
        for e_ in reversed(self.bsched):
            if e_[0] <= n:
                e = e_; break
        if e is None:
            return None
        a = min(n - e[0] + 1, NPH) / NPH
        return e[2] + a * (e[1] - e[2])

    def base_known(self, n):
        """步 n 的實際底盤是否已由「已收到的放行」決定：之後才收到的放行最早在 self.n＋1＋R_REM 生效。"""
        return n < self.n + 1 + R_REM

    def _acmd(self, m):
        if self.stage == 'approach' and len(m.data) == 6 and np.isfinite(m.data).all():
            self.acmd, self.acmd_t = np.array(m.data, float), self.t

    def _ho(self, m):
        try:
            d_ = json.loads(m.data)
        except Exception:                                             # noqa: BLE001
            d_ = {}
        if d_.get('what') == 'pick_app':                              # 取物封包（監督送；odom 座標）⇒ 下一拍快照帶給工作程序換取物控制器
            kind_ = d_['app'].get('kind', 'cyl')
            sent_ = getattr(self, 'pick_app_kinds', None) or set()    # 抽屜任務：drawer → observe → marker 各一次
            if self.stage == 'run' and (kind_ not in sent_ or kind_ == 'path_ext'):   # path_ext 每個抓取各一次（茶几、抽屜把手；s120d 第二次被擋）
                self.pick_app_kinds = sent_ | {kind_}
                self.pick_app_sent = dict(d_['app'])
                runner.extra = dict(getattr(runner, 'extra', None) or {}, pick_app=dict(d_['app']))
                T_k_ = 'T_grasp' if 'T_grasp' in d_['app'] else 'T_obs'   # 抽屜觀察封包只有觀察位姿
                if kind_ == 'door_close':                             # 回程關門：門扇綁定／解綁旗標重設（執行端同步）
                    self.door_close_mode, self.released, self.bindinfo, self.unbound_ack, self.door_bound_ack = True, False, None, None, None
                    self.door_bind2_sent, self.door_releasing2 = False, False
                    self.ctl('door_reset')
                if kind_ == 'dr_close':                               # 關抽屜：第二次夾把手。解除回報立即清（否則快照把舊 dr_unbound 帶給新流程）；
                    self.dr_unbound_ack, self.dr_reset_pending = None, True   # 連接／解除鎖存等控制器輸出歸零後才重設（s79：舊輸出 dr_attach 被重送 ⇒ 替身判無接觸連接中止）
                    self.ctl('drawer_reset')
                if d_['app'].get('drawer_pose') is not None:            # 視覺抽屜位姿 ⇒ 執行端（Isaac 筆偵測的內部範圍）同步
                    self.ctl('drawer_pose', pose=[float(x) for x in d_['app']['drawer_pose']])
                self.ev('pick_app', app={k_: v_ for k_, v_ in d_['app'].items() if k_ not in ('T_grasp', 'T_obs')},
                        grasp_xyz=([round(float(x), 4) for x in np.asarray(d_['app'][T_k_], float)[:3, 3]] if T_k_ in d_['app'] else None), target=T_k_)   # 關門封包只帶門角（s85d KeyError）
            return
        if d_.get('what') == 'pick_upd':                              # 邊走邊更新：抓取點平移（相對送出的封包；里程座標）⇒ 下一拍快照帶給控制器
            if self.stage == 'run' and getattr(self, 'pick_app_sent', None) is not None:
                runner.extra = dict(getattr(runner, 'extra', None) or {}, pick_upd=dict(d_['upd']))
            return
        if d_.get('what') == 'app':                                   # 單一控制器：接近開始（觀測觸發；監督端送）
            if self.stage == 'run' and getattr(self, 'app_t0', None) is None and self.ho is not None:
                self.app_t0 = self.t
                ap_ = dict(d_['app'])
                runner.extra = dict(getattr(runner, 'extra', None) or {}, app_start=dict(ap_, T_ref=d_['T_ref'], ref_ver=int(d_.get('ref_ver', 1)), t_obs_rel=float(d_.get('t_obs', self.t)) - self.t_h))
                self.ho['app'] = ap_
                t_rdy = (self.t - self.t_h) + float(ap_['T']) + G.SCHED['close_s'] + G.SCHED['confirm_s'] - DT
                self.fs_plan = dict(T_ref=np.asarray(d_['T_ref'], float), t_ready_rel=t_rdy, pending_submit=True)
                self.ev('app_start', app=ap_, fused=d_.get('fused'), t_ready_rel=round(t_rdy, 3))
            return
        if self.ho is None and self.stage == 'approach':
            try:
                self.ho = json.loads(m.data)
                self.ev('handover_request', n_h=self.ho['n_h'], ins=self.ho['ins'], ref_ver=self.ho['ref_ver'], t_obs=self.ho['t_obs'])
                ph = FCA.best_phase(self.rx_steps)                   # 交權步對齊 GUARD 取樣相位（同 D1：拍首＝相位 r，提案到下一次取樣有完整 NPH 步；c11：差 2 步時平滑器慢一步即漏放行）
                if ph is not None and D2_PHASE_ALIGN:
                    n0_ = int(self.ho['n_h']); sh = (ph - n0_) % NPH
                    if sh:
                        i0 = self.ho['ins']; T0 = float(i0['T']); d_ = sh * PHYS
                        s0, v0, a0 = float(i0['s0']), float(i0['v0']), float(i0['a0'])   # 插入剖面＝(s0,v0,a0)→(0,0,0) 的五次多項式（最小急動直線的剩餘段）；平移 d_ 取同一條曲線
                        T2, T3, T4, T5 = T0 ** 2, T0 ** 3, T0 ** 4, T0 ** 5
                        c3 = (20 * (0 - s0) - 12 * v0 * T0 - 3 * a0 * T2) / (2 * T3)
                        c4 = (30 * (s0 - 0) + 16 * v0 * T0 + 3 * a0 * T2) / (2 * T4)
                        c5 = (12 * (0 - s0) - 6 * v0 * T0 - a0 * T2) / (2 * T5)
                        C_ = [s0, v0, a0 / 2, c3, c4, c5]
                        s1 = sum(C_[k] * d_ ** k for k in range(6)); v1 = sum(k * C_[k] * d_ ** (k - 1) for k in range(1, 6)); a1 = sum(k * (k - 1) * C_[k] * d_ ** (k - 2) for k in range(2, 6))
                        self.ho['n_h'] = n0_ + sh
                        self.ho['ins'] = dict(s0=s1, v0=v1, a0=a1, T=T0 - d_)
                        if self.ho.get('app') is not None:            # 接近剖面同一時間軸平移（交權晚 d_）
                            ap_ = dict(self.ho['app']); ap_.update(T=ap_['T'] - d_, t_l0=ap_['t_l0'] - d_, T_b=max(ap_['T_b'] - d_, 0.5)); self.ho['app'] = ap_
                            self.ho['ins'] = dict(self.ho['ins'], T=ap_['T'])
                    self.ev('handover_phase_align', guard_phase=ph, n_h_req=n0_, shift=sh, n_h=self.ho['n_h'], ins=self.ho['ins'])
            except Exception as e:                                    # noqa: BLE001
                self.ev('handover_request_bad', err=repr(e)[:200])

    def stamp(self):
        from builtin_interfaces.msg import Time
        s = Time(); s.sec = int(self.t); s.nanosec = int(round((self.t - int(self.t)) * 1e9))
        return s

    def propose(self, u, n_eff=None):
        u = np.asarray(u, float)
        self.my_props.append([self.n, (self.n + D_STEPS) if n_eff is None else int(n_eff), False, u.copy()])
        if self.ca is not None:
            self.ca.propose(self.n, u, n_eff=n_eff)
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = (float(x) for x in u)
        if WAIT_CTRL_S > 0 and ISAAC:                                # 12/26 模擬加速：原速時安全鏈的取樣一定先於本拍新提案（平滑器 50 ms 才動一次）；跑快後新提案會搶先通過、底盤提早 5 步動。
            self.flush_prop()                                        # ⇒ 新提案等本拍的放行（取樣完成）收到再送（_rel）；第 2 步還沒收到就照送
            self.prop_hold = (m, self.n)
        else:
            self.p_grasp.publish(m)

    def flush_prop(self):
        if getattr(self, 'prop_hold', None) is not None:
            m_, self.prop_hold = self.prop_hold[0], None
            self.p_grasp.publish(m_)

    def _phi_hand(self, q9, phi_m):
        """手抓著門把 ⇒ 門角＝抓住那一刻的量測值 − 手繞門軸轉過的角度（跟估計的底盤位置同一個來源）；沒抓著 ⇒ 量測值原樣回傳。"""
        held = self.bindinfo is not None or (getattr(self, 'door_bound_ack', None) is not None and not getattr(self, 'door_releasing2', False))
        if not held:
            self._phi_ref = None
            return phi_m
        h = K.fk(q9, 'link_tcp')[:2, 3]; a = math.atan2(h[1], h[0])
        if getattr(self, '_phi_ref', None) is None:
            self._phi_ref = (a, phi_m)
        return self._phi_ref[1] - ((a - self._phi_ref[0] + math.pi) % (2 * math.pi) - math.pi)

    def phi_bound(self, q9):
        b = self.bindinfo
        pH = (K.fk(q9, 'link_tcp') @ b['T_EH'])[:3, 3]
        d = math.atan2(pH[1], pH[0]) - b['ang_bind']
        d = (d + math.pi) % (2 * math.pi) - math.pi
        return b['phi_bind'] - d

    def warn(self, why, detail):
        w_ = self.meta.setdefault('lenient_warnings', {})
        if why not in w_:
            w_[why] = dict(first_t=round(self.t, 3), detail=detail, n=0)
            self.ev('lenient_warning', why=why, detail=detail)
        w_[why]['n'] += 1

    def abort(self, why, **kw):
        if self.aborted is None:
            self.aborted = dict(why=why, t=round(self.t, 3), n=self.n, **kw)
            self.ev('engineering_abort', why=why, **kw)
            self.stage = 'end'
            self.ctl('abort', why=why)

    def step(self):
        try:
            self._step()
        except Exception:                                             # noqa: BLE001
            import traceback
            self.abort('exception', err=traceback.format_exc()[-1500:])

    def _isaac_state(self, m):
        """Isaac 每步狀態：[n, t, q9, φ（門扇實測）, 兩指, 設定點 6, 在途管線 8×9]。收到即跑本步邏輯並發本步命令（物理不等：Isaac 在配速空檔內收不到就保持上一筆並計數）。"""
        d = np.asarray(m.data, float)
        if self.stage == 'end' or len(d) < 20 + 9 * D_STEPS:
            return
        n_new = int(round(d[0])); q_new = d[2:11].copy()
        if SKIP_SAME_N and getattr(self, '_q_last', None) is not None and n_new <= self._q_last[0]:   # 12/28：同一步的狀態又送來（模擬時間沒前進）⇒ 不重複推進執行段
            self.meta['same_n_skipped'] = self.meta.get('same_n_skipped', 0) + 1
            return
        if getattr(self, '_q_last', None) is not None and n_new > self._q_last[0]:   # 實測速率（起點交權的靜止判準用）
            dt_ = (n_new - self._q_last[0]) * PHYS; dq_ = (q_new - self._q_last[1]) / dt_
            self.meas_rate = dict(base=float(np.hypot(dq_[0], dq_[1])), yaw=abs(float(dq_[2])), arm=float(np.abs(dq_[3:]).max()))
        self._q_last = (n_new, q_new.copy())
        self.n, self.t = n_new, float(d[1])
        self.q, self.phi, self.fing = q_new, float(d[11]), (float(d[12]), float(d[13]))
        if LASER_ODO:
            self.phi = self._phi_hand(q_new, self.phi)
        self.s = d[14:20].copy()
        ah_ = self.__dict__.setdefault('arm_hist', [])               # 逐步實測（n、手臂關節、該訊息回報的設定點）：偏置觀測用（只用實測，不用前推）
        ah_.append((n_new, q_new[3:].tolist(), self.s.tolist()))
        if len(ah_) > 40:
            del ah_[:-40]
        self.pipe = [d[20 + 9 * i:29 + 9 * i].copy() for i in range(D_STEPS)]
        k0_ = 20 + 9 * D_STEPS
        self.isaac_base_known = d[k0_:k0_ + 3 * (R_REM + 1)].reshape(-1, 3).copy() if len(d) >= k0_ + 3 * (R_REM + 1) else None   # Isaac 端已確定的實際底盤（步 n…n＋R_REM）
        k1_ = k0_ + 3 * (R_REM + 1)
        self.ffor = (float(d[k1_]), float(d[k1_ + 1])) if len(d) >= k1_ + 2 else None   # 兩指接觸力（取物證據；訊息尾端，舊版無此欄）
        self.step()

    def _nav_in_cb(self, m):
        try:
            d_ = json.loads(m.data)
        except Exception:                                             # noqa: BLE001
            return
        if d_.get('cfg'):
            self.nav_cfg = d_['cfg']
        self.nav_in, self.nav_in_t = d_, self.t

    def wait_ctrl(self):
        """12/26 模擬加速：拍首等本拍結果（執行端同時停在這一步等新段）。只等、不改任何判定；等到上限仍沒到 ⇒ 照原規則（晚到）。"""
        if runner.mode not in ('nominal', 'recover') or runner.pending is None:
            return
        w_ = time.perf_counter()
        runner.poll()
        while runner.got is None and time.perf_counter() - w_ < WAIT_CTRL_S and runner.proc.is_alive():
            time.sleep(0.0003)
            runner.poll()
        ms_ = (time.perf_counter() - w_) * 1e3
        st_ = self.meta.setdefault('wait_ctrl', dict(limit_s=WAIT_CTRL_S, n=0, n_wait=0, sum_ms=0.0, max_ms=0.0, n_timeout=0))
        st_['n'] += 1; st_['sum_ms'] = round(st_['sum_ms'] + ms_, 3); st_['max_ms'] = round(max(st_['max_ms'], ms_), 2)
        if ms_ > 1.0:
            st_['n_wait'] += 1
        if runner.got is None:
            st_['n_timeout'] += 1

    def pub_seg(self):
        """Isaac 本地播放用：本次提交的名目段（起始步、5 步手臂設定點與手指）＋其已核停止尾段（手臂設定點）。底盤不在段內（Isaac 依放行流執行）。"""
        if not ISAAC or runner.seg is None:
            return
        seg = runner.seg; tail = np.asarray(runner.tail, float) if runner.tail is not None else np.zeros((0, 9))
        data = [float(self.n), float(len(seg))]
        for e_ in seg:
            data += [float(x) for x in e_['arm_target']]
        data += [float('nan') if e_.get('finger') is None else float(e_['finger']) for e_ in seg]
        data += [float(len(tail))]
        for r_ in tail:
            data += [float(x) for x in r_[:6]]
        self.p_seg.publish(Float64MultiArray(data=data))

    def _d2_ack(self, m):
        try:
            c = json.loads(m.data)
        except Exception:                                             # noqa: BLE001
            return
        if c.get('what') == 'door_bound' and getattr(self, 'door_close_mode', False) and getattr(self, 'door_bound_ack', None) is None:   # 回程關門：門扇綁定生效
            self.door_bound_ack = c
            self.ev('door_bind2_ack', n_applied=c.get('n'))
        if c.get('what') == 'unbound' and getattr(self, 'unbound_ack', None) is None and (not getattr(self, 'door_close_mode', False) or getattr(self, 'door_releasing2', False)):
            self.unbound_ack = c
            self.ev('unbind_ack', n_applied=c.get('n'), req=c.get('req'))
        if c.get('what') == 'obj_detached' and getattr(self, 'obj_detach_ack', None) is None and getattr(self, 'obj_releasing', False) and c.get('req') == getattr(self, 'obj_req_n', None):   # 只收本次請求的回報（Isaac 會重送 1 s）   # 車尾收納盒：夾爪↔物體連接已解除
            self.obj_detach_ack = c
            self.ev('obj_detach_ack', n_applied=c.get('n'), req=c.get('req'), obj=c.get('obj'))
        if c.get('what') == 'drawer_unbound' and getattr(self, 'dr_unbound_ack', None) is None:   # 抽屜：夾爪↔抽屜連接已解除
            self.dr_unbound_ack = c
            self.ev('drawer_unbind_ack', n_applied=c.get('n'), req=c.get('req'))

    def ctl(self, what, **kw):
        if ISAAC:
            self.p_ctl.publish(String(data=json.dumps(dict(what=what, n=self.n, t=round(self.t, 3), **kw), default=str)))

    def plant_ext(self, q, s, pipe, u_in):
        """外部命令期受控對象一步（同 Isaac 執行器：命令進 8 步管線；手臂設定點積分、一階關節＋偏置；底盤照管線輸出）。"""
        pipe = pipe[1:] + [u_in]
        ue = pipe[0]
        q = q.copy(); s = s + PHYS * ue[3:]
        cs, sn = math.cos(q[2]), math.sin(q[2])
        q[:3] += PHYS * np.array([cs * ue[0] - sn * ue[1], sn * ue[0] + cs * ue[1], ue[2]])
        q[3:] = q[3:] + al * dead(s - q[3:] + dq(q))
        return q, s, pipe, ue

    def obs_publish(self):
        """合成觀察（5 Hz）：相機 FK；把手中心與兩端（±0.1 m）在影像內（邊距 5 px）、距離 0.12–3.0 m 才有效；有效時估計＝真值＋雜訊（相對擷取同刻底盤）。"""
        if self.t < self.t_next_obs - 1e-9:
            return
        self.t_next_obs = self.t + 0.2
        self.obs_seq += 1
        Tc = K.fk(self.q, W0.OPT); Ti = np.linalg.inv(Tc)
        ok = True
        for X_ in (T_true[:3, 3], T_true[:3, 3] + T_true[:3, 0] * 0.1, T_true[:3, 3] - T_true[:3, 0] * 0.1):
            pc = (Ti @ np.r_[X_, 1.0])[:3]
            if pc[2] < 0.12 or pc[2] > 3.0:
                ok = False; break
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                ok = False; break
        data = [float(self.obs_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.q[:3]]]
        if ok:
            Tn = T_true.copy(); Tn[:3, 3] += rng.normal(0, OBS_NOISE[0], 3)
            ax = rng.normal(0, 1, 3); ax /= np.linalg.norm(ax); ang = rng.normal(0, OBS_NOISE[1])
            Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            Tn[:3, :3] = (np.eye(3) + math.sin(ang) * Kx + (1 - math.cos(ang)) * Kx @ Kx) @ Tn[:3, :3]
            data += [float(x) for x in (np.linalg.inv(T3(self.q[:3])) @ Tn).reshape(-1)]
        else:
            data += [float('nan')] * 16
        data.append(self.t)
        self.p_obs.publish(Float64MultiArray(data=data))

    def _step(self):
        w = time.perf_counter()
        if getattr(self, '_gc_idle', False) and self.n % 5 == 2:          # 12/27 CTRL_GC_IDLE：自動回收已關，拍與拍中間做小回收
            import gc as _gc
            _gc.collect(1)
        if getattr(self, '_gc_refreeze', False) and self.n % 1000 == 999:
            import gc as _gc
            _gc.freeze()
        if self.w0 is None:
            self.w0, self.w_prev, self.max_gap = w, w, 0.0
        else:
            gap = w - self.w_prev
            self.max_gap = max(self.max_gap, gap)
            if gap > 1.5 * WN.DT / RTF:
                self.late_steps += 1
            self.w_prev = w
        o = None
        if self.stage in ('approach', 'prep'):
            u_b = self.cmd if (self.t - self.cmd_t <= 0.5 and self.cmd_t >= 0) else np.zeros(3)
            u_a = self.acmd if (self.t - self.acmd_t <= 0.2 and self.acmd_t >= 0) else np.zeros(6)
            if self.ho is not None and self.stage == 'approach' and self.ho.get('unified') and self.nav_cfg is None and self.n >= int(self.ho['n_h']) - NPH:
                ph_ = FCA.best_phase(self.rx_steps) or 0                 # 單一控制器：等導航求解設定到了才起點交權（求解器以導航設定建一次）；交權步順延並維持 GUARD 相位
                n_ = self.n + NPH + 3
                self.ho['n_h'] = n_ + ((ph_ - n_) % NPH)
            elif self.ho is not None and self.stage == 'approach' and self.ho.get('unified') and self.n > int(self.ho['n_h']) - NPH:   # 12/26 第 621 趟：狀態訊息比交權請求晚 2.6 s 接通 ⇒ 約定的交權步已過、直接 nack。起點整機靜止，順延到之後的同相位步
                ph_ = FCA.best_phase(self.rx_steps) or 0
                n_ = self.n + 3 * NPH; n_old_ = int(self.ho['n_h'])
                self.ho['n_h'] = n_ + ((ph_ - n_) % NPH)
                self.ev('handover_shift_late_start', n_h_old=n_old_, n_h=self.ho['n_h'])
            elif self.ho is not None and self.stage == 'approach' and self.n >= int(self.ho['n_h']) - NPH:
                self.begin_prep(u_b, u_a)
            if self.stage == 'prep' and self.n >= self.prep['n_h']:
                c_ = self.commit()
                if c_ is False:
                    return
            if self.stage in ('approach', 'prep'):
                if ISAAC:
                    u_now = np.asarray(self.pipe[0][:3], float)
                else:
                    self.q, self.s, self.pipe, ue = self.plant_ext(self.q, self.s, self.pipe, np.r_[u_b, u_a])
                    u_now = ue[:3]
                    self.obs_publish()
        if self.stage == 'run':
            k = self.n - self.n0
            fp_ = getattr(self, 'fs_plan', None)
            t_app0_ = (getattr(self, 'app_t0', None) - self.t_h) if getattr(self, 'app_t0', None) is not None else 0.0
            if PARK_STRICT_W and fp_ is not None and fp_.get('pending_submit') and self.ho.get('app') is not None and not fp_.get('park_rel') and self.ho['app'].get('base_goal') is not None:
                g_ = np.asarray(self.ho['app']['base_goal'], float); qb_ = np.asarray(self.q[:3], float)
                hq_ = [h_ for h_ in getattr(self, '_park_hq', []) if self.t - h_[0] <= 0.2] + [(self.t, qb_.copy())]; self._park_hq = hq_
                dth_ = max(hq_[-1][0] - hq_[0][0], 1e-3)
                v_ = float(np.hypot(*(hq_[-1][1][:2] - hq_[0][1][:2]))) / dth_ if len(hq_) > 1 else 9.0
                w_ = abs((float(hq_[-1][1][2]) - float(hq_[0][1][2]) + math.pi) % (2 * math.pi) - math.pi) / dth_ if len(hq_) > 1 else 9.0
                ok_ = float(np.hypot(qb_[0] - g_[0], qb_[1] - g_[1])) <= PARK_TOL_M_W and abs((float(qb_[2]) - float(g_[2]) + math.pi) % (2 * math.pi) - math.pi) <= PARK_TOL_YAW_W and v_ <= 0.02 and w_ <= 0.04
                fp_['park_ts'] = (fp_.get('park_ts') or self.t) if ok_ else None
                fp_.setdefault('park_w0', self.t)
                if (fp_['park_ts'] is not None and self.t - fp_['park_ts'] >= PARK_SETTLE_S_W - 1e-9) or self.t - fp_['park_w0'] > PARK_WAIT_MAX_S_W:
                    T_ = min(float(self.ho['app']['T']), PARK_DOOR_T)
                    self.ho['app']['T'] = T_
                    self.app_t0 = self.t; t_app0_ = self.t - self.t_h
                    fp_['t_ready_rel'] = (self.t - self.t_h) + T_ + G.SCHED['close_s'] + G.SCHED['confirm_s'] - DT
                    fp_['park_rel'] = True
                    self.ev('park_fs_resched', T=round(T_, 3), t_ready_rel=round(fp_['t_ready_rel'], 3), waited_s=round(self.t - fp_['park_w0'], 2))
            if fp_ is not None and fp_.get('pending_submit') and self.ho.get('app') is not None and (not PARK_STRICT_W or fp_.get('park_rel') or self.ho['app'].get('base_goal') is None) and self.t - self.t_h - t_app0_ >= float(self.ho['app']['T']) - FS_LEAD:
                self.submit_first(self.q.copy(), self.t - self.t_h)
            if self.fs is not None and self.fs.get('pending'):
                r = FSP.poll()
                if r is not None:
                    rid, Xd, feas, failed, fin, wall, info = r
                    if self.fs.get('async_ik') and isinstance(info, dict) and info.get('pred_ik_fail'):   # 非同步預測 IK 失敗：同原路徑（不重送、記 first_segment_pred_ik_fail）
                        self.fs = dict(pending=False, feasible=False, failed=['pred_ik'], info=dict(why=info.get('why'), ik_res_m=info.get('ik_res_m')), t_req=self.fs['t_req'], t_ready_rel=self.fs['t_ready_rel'], async_ik=True)
                        self.ev('first_segment_pred_ik_fail', ik_res_m=round(float(info.get('ik_res_m') or 9.0), 5), async_ik=True)
                        r = None
                    elif self.fs.get('async_ik') and isinstance(info, dict) and info.get('x_pred') is not None:
                        self.fs['x_pred'] = np.asarray(info.pop('x_pred'), float)
                if r is not None:
                    self.fs.update(pending=False, feasible=bool(feas), wall_s=round(wall, 3), t_done=round(self.t, 3), failed=failed, info=info)
                    self.ev('first_segment_result', feasible=bool(feas), wall_s=round(wall, 3), t_avail_rel=round(self.t - self.t_h, 3), failed=failed)
                    if not feas and getattr(self, 'fs_retries', 0) < FS_RETRY_MAX and getattr(self, 'fs_plan', None) is not None:   # 首段不可行 ⇒ 以最新狀態重送（最多 FS_RETRY_MAX 次；s34 r2 第一次重送時手臂仍在接近）；READY 預測自重送時刻起算；sigma_ok 等條件不放寬
                        self.fs_retries = getattr(self, 'fs_retries', 0) + 1
                        t_now_rel = self.t - self.t_h
                        self.fs_plan['t_ready_rel'] = max(float(self.fs_plan['t_ready_rel']), t_now_rel + FS_RETRY_LEAD + G.SCHED['close_s'] + G.SCHED['confirm_s'] - DT)
                        self.ev('first_segment_retry', t_ready_rel=round(self.fs_plan['t_ready_rel'], 3))
                        self.submit_first(self.q.copy(), t_now_rel)
                        Xd = None
                    if Xd is not None:
                        runner.extra = dict(door_rebind=dict(T_plan=self.fs['T_plan'].tolist(), T_HE_pred=self.fs['T_HE_pred'].tolist(), x_pred=self.fs['x_pred'].tolist(), Xd=np.asarray(Xd, float).tolist(),
                                                             ok=bool(feas), t_avail=self.t - self.t_h + NPH * PHYS, t_ready_pred=self.fs['t_ready_rel']))
            if k % NPH == 0:
                if self.ho is not None and self.ho.get('unified'):     # 單一控制器：導航前端本拍輸入（過期標記；附導航求解設定）
                    ni_ = dict(self.nav_in) if self.nav_in is not None else {'stale': True}
                    if self.t - self.nav_in_t > 0.3:
                        ni_['stale'] = True
                    if self.nav_cfg is not None:
                        ni_['cfg'] = self.nav_cfg
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, nav_in=ni_)
                if ISAAC and getattr(self, 'arm_hist', None):          # 偏置觀測：本拍邊界前 NPH＋1 筆連續實測
                    ah_ = [h_ for h_ in self.arm_hist if self.n - NPH <= h_[0] <= self.n]
                    if len(ah_) == NPH + 1 and all(ah_[i_ + 1][0] == ah_[i_][0] + 1 for i_ in range(NPH)):
                        runner.extra = dict(getattr(runner, 'extra', None) or {}, arm_hist=ah_)
                if getattr(self, 'ffor', None) is not None:
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, finger_force=list(self.ffor))
                if getattr(self, 'unbound_ack', None) is not None:     # 穿門段：執行端已回報解綁生效 ⇒ 快照帶給控制器
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, unbound=True)
                if getattr(self, 'dr_unbound_ack', None) is not None:  # 抽屜段：同上
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, dr_unbound=True)
                if getattr(self, 'door_bound_ack', None) is not None:
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, door_bound2=True)
                if getattr(self, 'door_close_mode', False) and getattr(self, 'door_releasing2', False) and getattr(self, 'unbound_ack', None) is not None:
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, door_unbound2=True)
                if getattr(self, 'obj_detach_ack', None) is not None:  # 收納盒：解除回報（控制器只在已發請求時採用）
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, obj_detached=True)
                if REL_EXEC and k > 0:
                    if ISAAC:                                        # Isaac 端已確定的實際底盤（同一份排程，不各算各的）
                        ib_ = getattr(self, 'isaac_base_known', None)
                        pb_ = [(ib_[i_].tolist() if (ib_ is not None and i_ < len(ib_) and np.isfinite(ib_[i_]).all()) else None) for i_ in range(NPH + D_STEPS)]
                    else:
                        pb_ = [(self.base_at(self.n + i_).tolist() if (self.base_known(self.n + i_) and self.base_at(self.n + i_) is not None) else None) for i_ in range(NPH + D_STEPS)]
                    runner.extra = dict(getattr(runner, 'extra', None) or {}, pipe_base=pb_)
                if k == 0:
                    runner.tick_boundary(self.q, self.t - self.t_h + NPH * PHYS, 0, phi=self.phi, finger=self.fing if ISAAC else None)
                    self.pub_seg()
                    self.propose(runner.prop0)
                else:
                    was = runner.mode
                    if WAIT_CTRL_S > 0 and ISAAC:
                        self.wait_ctrl()
                    rec = runner.tick_boundary(self.q, self.t - self.t_h + NPH * PHYS, k, phi=self.phi, finger=self.fing if ISAAC else None)
                    if WAIT_CTRL_S > 0 and ISAAC and runner.mode not in ('nominal', 'recover') and not getattr(self, 'seg_off_sent', False):   # 之後不會再有新段（控制器完成或作廢）⇒ 通知執行端別再等
                        self.seg_off_sent = True
                        self.ctl('seg_off', mode=str(runner.mode))
                    if ISAAC and PACE and rec.get('mode') is not None:    # 配速閥：本拍結果的模式／階段 ⇒ 目標 RTF（只改模擬推進速度，不改任何控制判定）
                        want_ = PACE.get('%s:%s' % (rec.get('mode'), rec.get('phase')), PACE.get(str(rec.get('mode')), RTF))
                        if want_ != getattr(self, 'pace_now', RTF):
                            self.pace_now = want_
                            self.ctl('pace', rtf=want_)
                            self.ev('pace', rtf=want_, mode=rec.get('mode'), phase=rec.get('phase'))
                    if rec.get('commit'):
                        self.pub_seg()
                        if rec.get('commit_step', k) >= k:
                            self.propose(rec['prop'])
                        if rec.get('bind') and self.bindinfo is None:
                            self.bindinfo = runner.last['bind']
                            self.ev('bind_committed')
                            self.ctl('bind')
                        if rec.get('attach') and not getattr(self, 'cyl_attached', False):   # 圓柱理想連接（夾住證據成立後；同門把 FixedJoint）
                            self.cyl_attached = True
                            self.ev('cyl_attach_committed')
                            self.ctl('attach_cyl', req_n=int(self.n))
                        if rec.get('door_bind2') and getattr(self, 'door_close_mode', False) and not getattr(self, 'door_bind2_sent', False):   # 回程關門：夾住證據成立 ⇒ 門扇理想綁定
                            self.door_bind2_sent = True
                            self.ev('door_bind2_committed')
                            self.ctl('bind', req_n=int(self.n))
                            if not ISAAC:
                                self.door_bound_ack = dict(what='door_bound', n=int(self.n))
                        if rec.get('door_release2') and getattr(self, 'door_close_mode', False) and not getattr(self, 'door_releasing2', False):   # 回程關門：關到位 ⇒ 解綁
                            self.door_releasing2 = True
                            self.ev('door_release2_committed')
                            self.ctl('unbind', req_n=int(self.n))
                            if not ISAAC:
                                self.unbound_ack = dict(what='unbound', n=int(self.n))
                        if rec.get('obj_release') and getattr(self, 'cyl_attached', False) and not getattr(self, 'obj_releasing', False):   # 車尾收納盒：放置構型到位 ⇒ 解除夾爪↔物體理想連接
                            self.obj_releasing, self.obj_req_n = True, int(self.n)
                            self.ev('obj_release_committed')
                            self.ctl('detach_obj', req_n=int(self.n))
                            if not ISAAC:
                                self.obj_detach_ack = dict(what='obj_detached', n=int(self.n), req=int(self.n))
                        if not rec.get('obj_release') and not rec.get('attach') and getattr(self, 'obj_releasing', False) and getattr(self, 'obj_detach_ack', None) is not None:   # 控制器已收到回報 ⇒ 重置（下一件可再連接）
                            self.obj_releasing, self.cyl_attached, self.obj_detach_ack = False, False, None
                            self.ev('obj_release_cleared')
                        if getattr(self, 'dr_reset_pending', False) and not rec.get('dr_attach') and not rec.get('dr_release'):   # 控制器已換關抽屜流程 ⇒ 重設鎖存
                            self.dr_attached, self.dr_released, self.dr_reset_pending = False, False, False
                            self.ev('drawer_latches_reset')
                        if rec.get('dr_attach') and not getattr(self, 'dr_attached', False):   # 抽屜把手理想連接（夾住證據成立後）
                            self.dr_attached = True
                            self.ev('drawer_attach_committed')
                            self.ctl('attach_drawer', req_n=int(self.n))
                        if rec.get('dr_release') and not getattr(self, 'dr_released', False):   # 拉開完成 ⇒ 解除夾爪↔抽屜；附開度估計（偵測用抽屜內部範圍）
                            self.dr_released = True
                            self.ev('drawer_release_committed', q_open=rec.get('q_open'))
                            self.ctl('unbind_drawer', req_n=int(self.n), q_open=rec.get('q_open'))
                            if not ISAAC:
                                self.dr_unbound_ack = dict(what='drawer_unbound', n=int(self.n), req=int(self.n))
                        if rec.get('release') and not getattr(self, 'released', False):   # 穿門段：放手 ⇒ 解除綁定（Isaac 移除 FixedJoint；乾跑門角不再跟手）
                            self.released, self.bindinfo = True, None
                            self.ev('release_committed')
                            self.ctl('unbind', req_n=int(self.n))
                        for e_ in (rec.get('events') or []):
                            if str(e_.get('what', '')).startswith(('pass_', 'pick_', 'park_', 'yield', 'ref_still', 'ret_cbf', 'furn_ref', 'next_via', 'no_path')):   # 11/21：會車選邊與診斷事件原本被濾掉（Isaac 62／70 誤判「沒有事件」）
                                self.ev(e_['what'], **{('ctrl_' + k_ if k_ in ('t', 'n', 'what') else k_): v_ for k_, v_ in e_.items() if k_ != 'what'})
                            if END_AT and e_.get('what') == END_AT and self.stage != 'end':   # B1 段落評估：指定控制事件出現 ⇒ 收尾（通知執行端結束）
                                self.ev('seg_end', at=END_AT, ctrl_t=e_.get('t'))
                                self.stage = 'end'
                                self.ctl('end')
                    elif was == 'nominal':
                        self.tail_props, self.tail_k0 = runner.tail_props(runner.tail, D_STEPS) if runner.tail is not None else [], k
                        self.ev('tail_started', why=rec.get('why'), roundtrip_ms=rec.get('roundtrip_ms'), ctrl_done=rec.get('ctrl_done'), n_tail_props=len(self.tail_props))
                    if rec.get('recover') is not None:                # 晚到恢復（D2_LATE_RECOVER）：照播已核尾段、控制器下一拍依實際尾段重設後再算
                        self.ev('late_recover', **rec['recover'], why=rec.get('why'), roundtrip_ms=rec.get('roundtrip_ms'), wall_since_send_ms=rec.get('wall_since_send_ms'))
                    if rec.get('recovered') is not None:
                        self.ev('late_recovered', **rec['recovered'])
                    if runner.mode in ('tail', 'recover') and self.tail_props is not None:
                        m_ = (k - self.tail_k0) // NPH
                        if 0 <= m_ < len(self.tail_props):
                            self.propose(self.tail_props[m_])
            if getattr(self, 'prop_hold', None) is not None and self.n - self.prop_hold[1] >= 2:
                self.meta['prop_hold_timeout'] = self.meta.get('prop_hold_timeout', 0) + 1
                self.flush_prop()
            if WAIT_CTRL_S > 0 and ISAAC:                             # 開門第一段在背景規劃時，請執行端照固定速度跑（規劃花的模擬時間才和原本一樣）
                bz_ = bool(self.fs is not None and self.fs.get('pending'))
                if bz_ != getattr(self, 'busy_sent', False):
                    self.busy_sent = bz_
                    self.ctl('busy', on=int(bz_))
            runner.poll()
            if ISAAC and runner.mode in ('nominal', 'recover'):       # 結果一到、符合提交條件（同 tick_boundary：期限內、附尾段、無中止）⇒ 立即下發，起始步＝下一拍首；拍首前沒到 ⇒ 兩邊都走尾段（判斷一致）
                g_, p_ = runner.got, runner.pending
                if g_ is not None and p_ is not None and g_[0] == 'seg' and g_[1]['ver'] == p_['ver'] and getattr(self, 'seg_pub_ver', None) != p_['ver']:
                    o_ = g_[1]; rt_ = (g_[2] - p_['w_send']) * 1e3
                    if rt_ <= runner.deadline_ms and o_['seg'] is not None and o_['abort'] is None and o_['tail'] is not None:
                        n_b = self.n0 + NPH * ((k // NPH) + 1)
                        tl_ = np.asarray(o_['tail'], float)
                        data = [float(n_b), float(len(o_['seg']))]
                        for e_ in o_['seg']:
                            data += [float(x) for x in e_['arm_target']]
                        data += [float('nan') if e_.get('finger') is None else float(e_['finger']) for e_ in o_['seg']]
                        data += [float(len(tl_))]
                        for r_ in tl_:
                            data += [float(x) for x in r_[:6]]
                        self.p_seg.publish(Float64MultiArray(data=data))
                        self.seg_pub_ver = p_['ver']
            o = runner.output()
            if o is None:
                self.stage = 'hold'
                self.hold = dict(t0=self.t, arm=self.last_arm.copy(), still=0, q_prev=self.q.copy(), phi_prev=self.phi, verified=None)
                self.ev('tail_done')
            elif self.ca is not None:
                ck = self.ca.check(self.n)
                if not ck['ok']:
                    if LENIENT or REL_EXEC:                              # 放行流不符只記錄、逐次計數：B 開啟時執行與預測都用實際放行值（Codex 20261117_150510：不再要求整形後逐值等於提案，要求執行、模型、回授一致）
                        self.warn('safety_chain_' + ck['why'], {k_: v_ for k_, v_ in ck.items() if k_ != 'ok'}); self.ca.viol = None   # 繼續核對、逐次計數（Codex 140048：不得關掉後宣稱只有一筆）
                    else:
                        self.abort('safety_chain_' + ck['why'], detail={k_: v_ for k_, v_ in ck.items() if k_ != 'ok'}); return
        if self.stage == 'hold':
            o = dict(arm_target=self.hold['arm'], base_twist=np.zeros(3), stopped=True)
            if self.ca is not None:
                ck = self.ca.check(self.n)
                if not ck['ok']:
                    if LENIENT or REL_EXEC:                              # 放行流不符只記錄、逐次計數：B 開啟時執行與預測都用實際放行值（Codex 20261117_150510：不再要求整形後逐值等於提案，要求執行、模型、回授一致）
                        self.warn('safety_chain_' + ck['why'], {k_: v_ for k_, v_ in ck.items() if k_ != 'ok'}); self.ca.viol = None   # 繼續核對、逐次計數（Codex 140048：不得關掉後宣稱只有一筆）
                    else:
                        self.abort('safety_chain_' + ck['why'], detail={k_: v_ for k_, v_ in ck.items() if k_ != 'ok'}); return
        if self.stage == 'end':
            return
        if self.stage in ('run', 'hold') and o is not None:
            self.last_arm = np.asarray(o['arm_target'], float).copy()
            tw = o['base_twist']
            if REL_EXEC:                                             # B：執行安全鏈實際放行值（不是被平滑器改寫前的提案）
                b_ = self.base_at(self.n)
                if b_ is not None:
                    self.rel_dev_max = max(self.rel_dev_max, float(np.abs(np.asarray(b_) - np.asarray(tw, float)).max()))
                    dv_ = float(np.abs(np.asarray(b_) - np.asarray(tw, float)).max())
                    if dv_ > 0.003 and len(self.rel_dev_log) < 80:
                        self.rel_dev_log.append(dict(n=self.n, k=self.n - self.n0, stage=self.stage, mode=runner.mode, applied=[round(float(x), 4) for x in b_], ctrl=[round(float(x), 4) for x in tw], dev=round(dv_, 4)))
                    tw = b_
            if ISAAC:                                                # Isaac 端本地播放已核段／尾段（/d2/seg），本節點不逐步發命令
                pass
            else:
                cs, sn = math.cos(self.q[2]), math.sin(self.q[2])
                self.q[:3] += PHYS * np.array([cs * tw[0] - sn * tw[1], sn * tw[0] + cs * tw[1], tw[2]])
                self.q[3:] = self.q[3:] + al * dead(o['arm_target'] - self.q[3:] + dq(self.q))
                if self.bindinfo is not None:
                    self.phi = self.phi_bound(self.q)
                if self.ho is not None and self.ho.get('unified') and self.bindinfo is None:
                    self.obs_publish()                               # 單一控制器（乾跑）：起點即交權，交權後也照常產生合成觀察（同 Isaac 端偵測持續運作）
            u_now = np.asarray(tw, float)
        if not (np.isfinite(self.q).all() and math.isfinite(self.phi)):
            self.abort('state_nonfinite'); return
        if self.n % NPH == 0:                                        # 執行器端實測淨空監看（同 D1；交權前也監看，門檻同核對門檻）
            c = W_.clear_door(np.r_[self.q, self.phi], T_true)
            self.meta.setdefault('meas_clear_min', {k_: 9.0 for k_ in ('env', 'base', 'self', 'shell_bar')})
            for k_ in self.meta['meas_clear_min']:
                self.meta['meas_clear_min'][k_] = min(self.meta['meas_clear_min'][k_], float(c[k_]))
            bad = [k_ for k_ in ('env', 'base', 'self') if c[k_] < W_.THR[k_]] + (['shell_bar'] if c['shell_bar'] < W_.THR['shell_bar'] and self.stage != 'approach' else [])
            if bad and LENIENT:
                self.warn('measured_clearance', {k_: round(float(c[k_]), 4) for k_ in bad})
            elif bad:
                self.abort('measured_clearance', bad=bad, at={k_: round(float(c[k_]), 4) for k_ in bad}); return
        if self.stage == 'hold':
            h = self.hold; SS = X.STOP_STILL
            ok_ = (float(np.abs(self.q[3:] - h['q_prev'][3:]).max()) / PHYS < SS['arm_rps'] and float(np.hypot(*(self.q[:2] - h['q_prev'][:2]))) / PHYS < SS['base_mps']
                   and abs(self.q[2] - h['q_prev'][2]) / PHYS < SS['yaw_rps'] and abs(self.phi - h['phi_prev']) / PHYS < SS['door_rps'])
            h['still'] = h['still'] + 1 if ok_ else 0
            h['q_prev'], h['phi_prev'] = self.q.copy(), self.phi
            if h['still'] * PHYS >= SS['hold_s']:
                h['verified'] = True; self.ev('settled_verified', since_tail_done_s=round(self.t - h['t0'], 3)); self.stage = 'end'
            elif self.t - h['t0'] >= SS['timeout_s']:
                h['verified'] = False; self.ev('not_settled_after_tail'); self.stage = 'end'
        # ---- 發布
        if ISAAC:                                                    # Isaac 模式：時鐘／odom／關節／真值／掃描都由 Isaac 執行器發
            self.rows.append([self.t, *self.q, self.phi, *u_now, {'approach': 0, 'prep': 1, 'run': 2, 'hold': 3, 'end': 4}[self.stage], float(runner.mode == 'nominal'), float(self.bindinfo is not None), time.perf_counter() - self.w0])
            if self.stage == 'end':
                self.ctl('end')
            return
        self.t = round(self.t + PHYS, 10)
        self.n += 1
        ck_ = Clock(); ck_.clock = self.stamp(); self.p_clock.publish(ck_)
        if self.n % 2 == 0:
            m = Odometry(); m.header.stamp = self.stamp(); m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'
            m.pose.pose.position.x, m.pose.pose.position.y = float(self.q[0]), float(self.q[1])
            m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(self.q[2] / 2), math.sin(self.q[2] / 2)
            m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = (float(x) for x in u_now)
            self.p_odom.publish(m)
            js = JointState(); js.header.stamp = self.stamp(); js.name = WN.ARM + ['finger_joint1', 'finger_joint2']
            js.position = [float(x) for x in self.q[3:]] + [0.0089, 0.0089]; self.p_js.publish(js)
            s_end = self.s + PHYS * sum(p_[3:] for p_ in self.pipe)
            self.p_truth.publish(Float64MultiArray(data=[self.t, *[float(x) for x in self.q], *[float(x) for x in self.s], *[float(x) for x in s_end], *[float(x) for x in np.concatenate(self.pipe)]]))
        if self.n % 10 == 0:
            cy, sy = math.cos(self.q[2]), math.sin(self.q[2])
            pl = self.q[:2] + np.array([cy * self.lidar_xy[0] - sy * self.lidar_xy[1], sy * self.lidar_xy[0] + cy * self.lidar_xy[1]])
            r = leaf_cast(pl, self.q[2], self.phi, WN.ray_cast(pl, self.q[2], self.boxes))
            m = LaserScan(); m.header.stamp = self.stamp(); m.header.frame_id = 'lidar_link'
            m.angle_min, m.angle_max, m.angle_increment = WN.SCAN_MIN, WN.SCAN_MAX, WN.SCAN_INC
            m.range_min, m.range_max = WN.RANGE_MIN, WN.RANGE_MAX
            m.ranges = [float(x) for x in r]; self.p_scan.publish(m)
        self.rows.append([self.t, *self.q, self.phi, *u_now, {'approach': 0, 'prep': 1, 'run': 2, 'hold': 3, 'end': 4}[self.stage], float(runner.mode == 'nominal'), float(self.bindinfo is not None), time.perf_counter() - self.w0])
        if self.t >= T_END:
            self.ev('t_end'); self.stage = 'end'

    def begin_prep(self, u_b, u_a):
        """n_h−NPH：以自身真狀態前推到 n_h（現有管線＋保持目前放行底盤命令與手臂命令）⇒ D2 封包；送工作程序建控制器並算接手拍；送首段規劃。"""
        n_h = int(self.ho['n_h'])
        q, s, pipe = self.q.copy(), self.s.copy(), [p_.copy() for p_ in self.pipe]
        for _ in range(n_h - self.n):
            q, s, pipe, _ = self.plant_ext(q, s, pipe, np.r_[u_b, u_a])
        T_ref = np.asarray(self.ho['T_ref'], float)
        t_h = n_h * PHYS
        pk = dict(ver=1, s=s.tolist(), pipe=[p_.tolist() for p_ in pipe], u_last=pipe[-1].tolist(), u_prev=pipe[-1 - NPH].tolist(), off_static=dq(q).tolist(),
                  ins=self.ho['ins'], T_ref=T_ref.tolist(), t_obs_rel=float(self.ho['t_obs']) - t_h, ref_ver=int(self.ho['ref_ver']), win=self.ho.get('win', [0.0, 0.22]))
        if self.ho.get('app') is not None:
            T_rel0 = np.linalg.inv(T3(q[:3])) @ K.fk(q, 'link_tcp')
            pk['app'] = dict(self.ho['app'], b0=[float(x) for x in q[:3]], T_rel0=T_rel0.tolist())
        pk['unified'] = bool(self.ho.get('unified'))
        if SEG_AT == 'table':                                         # B1 茶几段起點：交權時的預測構型與門扇角（建穿門控制器用）
            pk['seg_q'], pk['seg_phi'] = q.tolist(), float(self.phi)
        if pk['unified'] and self.nav_in is not None:              # 求解器第一拍就以導航設定建立（設定隨封包送）
            pk['nav_in0'] = dict(self.nav_in, cfg=self.nav_cfg)
        self.meta['d2_packet'] = pk
        self.prep = dict(n_h=n_h, q_pred=q, s_pred=s, pipe_pred=[p_.copy() for p_ in pipe], u_hold=np.r_[u_b, u_a], w=time.perf_counter())
        runner.start_rx()
        runner.prepare_takeover(pk, q.copy(), 0.0, 0, phi=self.phi)
        # 首段：預測 READY（插入 T＋閉爪＋確認−一拍；底盤以 V 沿 d_world）。進走廊即交權（app）時改在抓取前 FS_LEAD 秒以當時實際構型送（交權當下手臂仍在導航姿態，IK 種子會落到別的分支：c28 qp_infeasible）
        t_ready_rel = float(self.ho['ins']['T']) + G.SCHED['close_s'] + G.SCHED['confirm_s'] - DT
        self.fs = None
        self.fs_plan = dict(T_ref=T_ref, t_ready_rel=t_ready_rel, pending_submit=self.ho.get('app') is not None)
        if self.ho.get('app') is None and not self.ho.get('unified'):
            self.submit_first(q, 0.0)
        if self.ho.get('unified'):
            self.fs_plan['pending_submit'] = False                    # 單一控制器：首段在接近開始後才送
        self.t_h = t_h
        self.stage = 'prep'
        self.ev('d2_prepare', n_h=n_h, t_h=round(t_h, 3), t_ready_rel=round(t_ready_rel, 3), ins=self.ho['ins'], base_h=[round(float(x), 4) for x in q[:3]])

    def submit_first(self, q, t_rel_now):
        fp = self.fs_plan
        T_ref, t_ready_rel = fp['T_ref'], fp['t_ready_rel']
        vw_ = V * d_world
        if t_rel_now > 0.0:                                          # 接近中送：以目前實際底盤命令（管線末筆、轉世界）前推（W-GMPC 底盤未必等於參考速度；c31 預測位置跑過頭 IK 不可達）
            ub_ = np.asarray(self.pipe[-1][:3], float); c_, s_ = math.cos(q[2]), math.sin(q[2])
            vw_ = np.array([c_ * ub_[0] - s_ * ub_[1], s_ * ub_[0] + c_ * ub_[1]])
        b_pred = q[:3] + np.r_[vw_ * (t_ready_rel - t_rel_now), 0.0]
        bg_ = (self.ho.get('app') or {}).get('base_goal') if FS_PRED_GOAL else None
        if bg_ is not None and t_rel_now > 0.0:                      # Howard 11/25「車到 TCP 到」：接近提早到 1.0 m、底盤 0.26 m/s 時送首段，直線外推過頭 0.5 m ⇒ 預測 IK 殘差 4.9 cm（第 133 趟）⇒ 預測＝底盤停在抓取底盤位（同一控制器等減速收斂到此）、速度 0
            b_pred = np.asarray(bg_, float)[:3].copy(); vw_ = np.zeros(2)
        Tg_ = T_at(T_ref, float(os.environ.get('B_S_FINAL', '0.0015')))   # Codex 192427：首段預測用與接近目標相同的名目抓姿（含深度留量）
        if FS_ASYNC_IK:                                              # 12/14 求解過長：預測 IK 搬到首段規劃程序（同一段程式、同一組輸入）；主程序只送快照，不再同步卡 47–53 ms（542／419 晚到收尾）
            T_HE_pred = np.linalg.inv(T_ref) @ Tg_
            W_.set_model(phi0=phi_b, finger_q=FQ)                    # 主程序模型狀態與原路徑相同（量測用 clear_door）
            FSP.submit(1, dict(pred=dict(q=np.asarray(q, float).copy(), b_pred=np.asarray(b_pred, float).copy(), vw=np.asarray(vw_, float).copy(), Tg=Tg_),
                               T_WH0=T_ref, T_HE=T_HE_pred, x0=None, v0=None, H=H, goal=GOAL, fq=FQ, phi_model=phi_b, try_final=False))
            self.fs = dict(pending=True, T_plan=T_ref, T_HE_pred=T_HE_pred, x_pred=None, t_ready_rel=t_ready_rel, t_req=round(self.t, 3), async_ik=True)
            fp['pending_submit'] = False
            self.ev('first_segment_request', t_rel=round(t_rel_now, 3), async_ik=True)
            return
        qa_pred, res_ = None, 9.0
        for seed0 in (q[3:], np.array([-0.354, -0.088, 1.435, -1.421, -0.358, -0.157])):   # 預測底盤離目前較遠：底盤分段前推、逐步接續種子（c30：一步解殘差 3.1 cm）
            qa_ = np.asarray(seed0, float).copy()
            for f_ in np.linspace(0.0, 1.0, 7)[1:]:
                qa_ = ik(q[:3] + f_ * (b_pred - q[:3]), Tg_, qa_)
            r_ = float(np.linalg.norm(K.fk(np.r_[b_pred, qa_], 'link_tcp')[:3, 3] - Tg_[:3, 3]))
            if r_ < res_:
                qa_pred, res_ = qa_, r_
            if r_ < 1e-6:
                break
        T_HE_pred = np.linalg.inv(T_ref) @ Tg_
        x_pred = np.r_[b_pred, qa_pred, phi_b]
        W_.set_model(phi0=phi_b, finger_q=FQ)
        try:
            hp = W_.DoorWBOpt(T_ref, np.eye(4), x_pred, GOAL, N=2, dt=0.2, T_HE=T_HE_pred, project_start=False)
        except ValueError as e_:
            self.fs = dict(pending=False, feasible=False, failed=['pred_ik'], info=dict(why=str(e_)[:120], ik_res_m=res_), t_req=round(self.t, 3), t_ready_rel=t_ready_rel)
            self.fs_plan['pending_submit'] = False
            self.ev('first_segment_pred_ik_fail', ik_res_m=round(res_, 5))
            return
        v_pred = np.r_[vw_, 0.0, hp.closure_velocity(x_pred, np.r_[vw_, 0.0], 0.0), 0.0]
        FSP.submit(1, dict(T_WH0=T_ref, T_HE=T_HE_pred, x0=x_pred, v0=v_pred, H=H, goal=GOAL, fq=FQ, phi_model=phi_b, try_final=False))
        self.fs = dict(pending=True, T_plan=T_ref, T_HE_pred=T_HE_pred, x_pred=x_pred, t_ready_rel=t_ready_rel, t_req=round(self.t, 3))
        fp['pending_submit'] = False
        self.ev('first_segment_request', t_rel=round(t_rel_now, 3))

    def commit(self):
        """n_h：實際狀態對預測（設定點、管線、關節）＋第一段準時附尾段 ⇒ 原子切換；否則 nack。"""
        P = np.array(self.pipe); Pp = np.array(self.prep['pipe_pred'])
        d_base = float(np.abs(P[:, :3] - Pp[:, :3]).max()); d_arm = float(np.abs(P[:, 3:] - Pp[:, 3:]).max())
        d_s = float(np.abs(self.s - self.prep['s_pred']).max()); d_q = float(np.abs(self.q - self.prep['q_pred']).max())
        if ISAAC:                                                    # Isaac：實測物理對模型預測不會逐位元相同 ⇒ 承接容差（關節 5e-3、設定點 1e-3、底盤管線 0.02 m/s、手臂管線 0.05 rad/s）
            extra = d_base <= ISAAC_TOL['base'] and d_arm <= ISAAC_TOL['arm'] and d_s <= ISAAC_TOL['s'] and d_q <= ISAAC_TOL['q']
        else:
            extra = d_base <= TOL['base'] and d_arm <= TOL['arm'] and d_s <= 1e-9 and d_q <= 1e-6
        ph = FCA.best_phase(self.rx_steps)
        mr_ = getattr(self, 'meas_rate', None)
        static_ = (bool(self.ho.get('unified')) and float(np.abs(np.asarray(self.pipe)).max()) <= 1e-9
                   and mr_ is not None and mr_['base'] < STILL_B and mr_['yaw'] < STILL_B and mr_['arm'] < 0.002)   # 起點交權前整機靜止：在途管線全零＋實測速率（既有停穩判準；Codex 20261117_181645）
        wait_ = ISAAC and static_ and (time.perf_counter() - self.prep['w']) < 1.0
        ok, rec = runner.commit_takeover(0, extra_ok=extra, why_not=None if extra else 'state_mismatch', wait_ok=wait_)
        if not ok and rec.get('why') == 'waiting':                    # Isaac 起點交權：第一段結果未到（c：狀態訊息成批到達，準備→交權只隔 3.9 ms 牆鐘）⇒ 順延一整拍（維持相位），交權前整機靜止、不影響物理
            self.prep['n_h'] += NPH
            self.prep['n_wait'] = self.prep.get('n_wait', 0) + 1
            return None
        if ok and self.prep.get('n_wait'):
            self.t_h = self.n * PHYS                                   # 控制器時間零點＝實際交權步（第一段以靜止狀態算，時間平移不影響）
            rec['n_wait'] = self.prep['n_wait']
        rec.update(d_base=round(d_base, 6), d_arm=d_arm, d_s=d_s, d_q=d_q, guard_phase=ph, n_mod=self.n % NPH, wall_prep_ms=round((time.perf_counter() - self.prep['w']) * 1e3, 1))
        rec['n_ctrl'] = rec.pop('n', None)
        self.meta['takeover'] = rec
        if not ok:
            self.ev('d2_nack', **rec)
            self.p_xs.publish(String(data=json.dumps(dict(what='d2_nack', t=round(self.t, 3)))))
            self.abort('d2_nack', rec=rec)                           # 交權未成（本乾跑：照實中止，不續跑）
            return False
        rel = np.array(self.rx_log[-1][1:]) if self.rx_log else np.zeros(3)
        self.ca = FCA.ChainAlign(D_STEPS, NPH, pre_release=rel)
        self.n0, self.stage = self.n, 'run'
        self.ev('d2_takeover', **rec)
        self.ctl('takeover', n0=self.n)
        return True

    def save(self):
        try:                                                         # 單一控制器：工作程序內每拍求解紀錄（時間、毫秒、TCP 誤差、狀態、參考來源、障礙數、CBF 作用數）
            if getattr(runner, '_rx', None) is not None:              # 接收執行緒先停（避免搶走 get 的回覆）
                runner._rx_stop = True; runner._rx.join(0.5); runner._rx = None
            g_ = runner.get(['wg_log', 'cfg_src', 'app_prof', 'phase', 'stop', 'bias_obs', 'bias_log'], timeout=3.0)
            self.meta['wg'] = {k_: (v_[-600:] if k_ == 'wg_log' and v_ else v_) for k_, v_ in (g_ or {}).items()} if isinstance(g_, dict) else str(g_)[:300]
        except Exception as e_:                                       # noqa: BLE001
            self.meta['wg'] = repr(e_)[:200]
        LG = [r for r in runner.log if 'compute_ms' in r]
        by = {}
        for m_ in ('grasp', 'open'):
            L_ = [r for r in LG if r.get('mode') == m_]
            a = np.array([r['roundtrip_ms'] for r in L_]) if L_ else np.zeros(0)
            by[m_] = dict(n=len(L_), n_commit=sum(1 for r in L_ if r.get('commit')), roundtrip_ms=None if not len(a) else dict(p50=round(float(np.median(a)), 1), p95=round(float(np.percentile(a, 95)), 1), max=round(float(a.max()), 1), n_over_50=int((a > 50).sum())))
        R = np.array(self.rows, float)
        wall = float(R[-1, -1]) if len(R) else 0.0
        self.meta.update(rel_exec=dict(on=REL_EXEC, n_sched=len(self.bsched), n_late=self.n_rel_late, dev_max_vs_proposal=round(self.rel_dev_max, 5), dev_log=self.rel_dev_log, late_props=[p_[:3] for p_ in self.my_props if not p_[2]][:20]), by_mode=by, late=runner.late, late_recover=dict(on=AE.LATE_RECOVER, n_recovered=runner.n_recovered, n_late_ticks=len(runner.late_log), log=runner.late_log[:60]), aborted=self.aborted, settled_after_tail=None if self.hold is None else self.hold['verified'], chain_align=None if self.ca is None else self.ca.report(),
                         sim_s=round(self.t, 3), wall_s=round(wall, 3), rtf_actual=round(self.t / wall, 3) if wall > 0 else None, timer_late_steps=self.late_steps,
                         phi_end_deg=round(math.degrees(self.phi), 3), first_segment=None if self.fs is None else {k_: v_ for k_, v_ in self.fs.items() if k_ not in ('T_plan', 'T_HE_pred', 'x_pred')},
                         handover=[e for e in runner.events if e.get('what') == 'handover_trial_is_tick'], p2=[e for e in runner.events if e.get('what') in ('p2_result', 'staged')],
                         ctrl_events=runner.events[-60:], t_h=getattr(self, 't_h', None), T_true=T_true.tolist())
        json.dump(self.meta, open(OUT + '_d2w.json', 'w'), ensure_ascii=False, indent=1, default=str)
        np.savez_compressed(OUT + '_d2w.npz', rows=R, cols=np.array(['t', 'x', 'y', 'th', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6', 'phi', 'ux', 'uy', 'uw', 'stage', 'nominal', 'bound', 'wall']),
                            log=np.array([json.dumps(r, default=str) for r in runner.log]))


def main():
    import ctrl_rt as _RT
    _RT.bg_stdout(); _RT.lock_memory('世界節點')                          # 12/27：不等硬碟（CTRL_LOG_BG、CTRL_MLOCK，預設關）
    rclpy.init()
    w = WorldD2()
    if os.environ.get('D2W_GC_FREEZE', '1') == '1':                  # 11/24 RTF 1：第 121 趟控制伺服器處理拍首慢約 14 ms（快照送出後 35.9 ms 就到下一拍首 ⇒ not_ready）⇒ 既有物件移出回收追蹤，之後每 1000 步再凍結
        import gc as _gc
        _gc.collect(); _gc.freeze()
        w._gc_refreeze = True
        if os.environ.get('CTRL_GC_IDLE', '0') == '1':
            _gc.disable(); w._gc_idle = True
    ex_ = None
    if os.environ.get('D2W_ROS_EXEC', '1') == '1':                   # 常駐執行器（rclpy.spin_once(node) 每次都把節點加入再移出全域執行器；本節點每秒 100 則狀態）
        from rclpy.executors import SingleThreadedExecutor
        ex_ = SingleThreadedExecutor()
        ex_.add_node(w)
    print('[d2w] world_ready', flush=True)
    try:
        while rclpy.ok() and w.stage != 'end':
            rclpy.spin_once(w, executor=ex_, timeout_sec=0.05)
    except (SystemExit, KeyboardInterrupt):
        pass
    except Exception as e_:                                           # noqa: BLE001
        if type(e_).__name__ != 'ExternalShutdownException':           # 常駐執行器在外部關閉（SIGTERM）時拋此例外＝正常收尾
            raise
    finally:
        try:
            w.ev('world_end')
            w.save()
        except Exception as e:                                        # noqa: BLE001
            print('save failed', repr(e), flush=True)
        time.sleep(float(os.environ.get('D2_LINGER_S', '0')))           # 診斷：讓工作程序的遲到診斷輸出來得及印
        runner.close()
        for x_ in (SHARED, CSW, BG, FSP):
            try:
                x_.close()
            except Exception:                                         # noqa: BLE001
                pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
