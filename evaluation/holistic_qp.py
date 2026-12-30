#!/usr/bin/env python3
"""Holistic 反應式全身 QP（W1／E0 外部基線「holistic_qp_adapted」）。2026-11-29 建立。

原作：J. Haviland, N. Sünderhauf, P. Corke, "A Holistic Approach to Reactive Mobile Manipulation," IEEE RA-L 7(2):3122–3129, 2022；
參考實作 https://jhavl.github.io/holistic/（全向平台範例）。每週期以目前狀態解一次 QP，沒有預測視窗：

    min_x  ½ xᵀ Q x + cᵀ x,   x = [u_b (底盤本體 vx, vy, ω), q̇ (手臂 6), δ (末端速度鬆弛 6)]
    s.t.   J_b u_b + J_a q̇ + δ = ν                      全身微分運動學（世界座標）
           關節速度阻尼（ρ_i, ρ_s, ξ）、速度與加速度框
    Q = diag((Y/e)·I₃, Y·I₆, (1/e)·I₆)                 底盤權重與鬆弛權重隨離目標距離 e 縮放（原作）
    c = [0, 0, −k_ε·θ_ε, −∇_q m(q), 0₆]                底盤朝向末端（θ_ε＝末端在底盤座標的方位角）、手臂可操作度梯度（原作）

本研究的移植方式（論文須照列；不宣稱重現原平台性能）：
 1. 介面：包在共用全身求解器（door_motm_grasp_ctrl.shared_mpc）的 solve 外（HOLISTIC=1）。任務參考、感知、選位、狀態機、
    停止尾段核對、執行端與導航防護全部與 WB-MPC 共用 ⇒ 完整控制配置比較，不是單一因素消融。
 2. 時變參考：原作是靜止目標的 p_servo；本研究的 TCP 參考隨時間移動（移動中抓取、開門弧線、拉抽屜）⇒
    ν＝參考前饋 (T_seq[0]→T_seq[1])/dt＋k·誤差(T_seq[0])，k＝1.5（原作 p_servo 增益）。
    e（權重縮放用的「離目標距離」）＝末端到視窗末參考 T_seq[N]（約 1 s 後）的平移 L1 距離，下限 E_MIN。
 3. 位置命令介面：QP 解出的關節速度 q̇ 直接當設定點速度（s⁺＝s＋dt·q̇），不使用本研究辨識的設定點模型或偏差補償。
 4. 全向底盤三自由度：J_b＝J_world[:, :3]·B(θ)（本體速度 → 世界速度）。
 5. 共同硬體限制（與 WB-MPC 同值、同來源）：底盤速度框（含各階段速度框）、底盤加速度框、輪速超限等比縮放；
    手臂速度框、對上一筆的加速度框、設定點限位（lo/hi ± margin）。
 6. 共同安全：先解同一個導航底盤問題（arm hold；CBF 對行人與未知物、輪速）——判煞停時照煞停、手臂有界減速，
    與 WB-MPC 作用模式的第一步相同。Holistic 本身沒有避障項，未另加；WB-MPC 專屬的接觸管道、門扇底盤淨空、
    手臂連桿避碰列、姿態偏好不給 Holistic。
 7. 底盤座標任務（tcp_rel_base：持物、放盒、收臂）：底盤照導航 hold 解，Holistic 只解手臂（原作沒有此模式）。
 8. 到達淡出：原作在到達（p_servo 誤差 L1＜0.1）時整個停止；本研究任務到達後還要閉爪、開門、拉抽屜。零空間線性項（可操作度、
    底盤朝向）若持續作用，冗餘自由度會自我運動（到位時實測約 0.8 rad/s、側向抓取時底盤約 0.24 rad/s），接觸停止核對不過
    （替身 h1s 門把閉爪）⇒ 兩項乘 w＝clip((e−E_ARR)/E_FADE, 0, 1)，E_ARR＝E_FADE＝0.1 m：e≥0.2 m 為原作，e≤0.1 m 只做末端追蹤。
    閉鏈接觸（開門，參數帶 contact_tube）時 w＝0：開門參考 1 s 後已在 0.35 m 外，淡出不會作用，自我運動使開門首段規劃不可行（h9s）。
 9. 到達停止：參考連續靜止 ≥1 s、末端誤差 ≤2 mm 且 ≤1° ⇒ 底盤與手臂在加速度框內減速到 0 並保持（遲滯：>4 mm 或 >2° 才恢復追蹤）。
    沒有這條時，到位後的伺服殘差使手臂持續微動，下游開門首段規劃與交接核對要求的靜止起點不成立（替身 h3s 門把 READY 後 accept_timeout）。
    試過而棄用：插入一結束就停（凍住殘差，h4s 閉爪前鎖定預算超標）；設定點層 IK 保持（手腕近奇異時大轉、指尖擦把手橫桿，h5s–h8s）。
 10. 其他實作：子類別覆寫 solve（開門執行層會 deepcopy 求解器）；比例增益維持原作 1.5（h6s／h7s 試過 4，失敗與增益無關）。
 11. 底盤跟隨共同底盤參考：原作底盤運動完全由 QP 決定。本研究同案例各方法共用同一目標封包（導航路徑、區域規劃選的抓取站位、開門底盤序列）；
    不跟隨時抓取站位偏離區域規劃，開門首段（door_wbopt 全身軌跡最佳化）從該狀態不可行、閉爪閘門不放行（h11s）。
    ⇒ 成本加 w_b·‖u_b − u_ref‖²（u_ref＝參考本體速度＋K_BREF·本體座標位姿誤差；w_b＝W_BREF·clip(e/0.2,0,1)，參考靜止時 0；W_BREF＝K_BREF＝1）；
    手臂與冗餘解法仍為 Holistic。固定權重 1／0.3／0.6 分別撞到外殼擦橫桿、站位偏 86 mm 交接不過、接觸中鎖定偏差超標（h14s–h16s）。
 12. 變體 HOL_SPCOMP＝1（holistic_qp_adapted＋設定點模型）：位置命令介面不再直接積分 q̇，而是以本研究辨識的設定點模型
    （τ＝phys_dt/α）把 Holistic 解出的關節速度 q̇ 換成設定點速度命令 u＝q̇＋τ·(q̇−v̂)/dt，v̂＝實際下達命令經一階延遲的關節速度估計
    （設定點自身積分、靜態偏移在積分中自然形成；用上一拍想要的 q̇ 代替 v̂ 時命令被夾後補過頭，h21s–h23s）；
    初版以量測角算 s＝q＋q̇·dt＋τ·q̇−bias/α，量測抖動經 τ/dt 放大使命令忽大忽小（h19s／h20s）而棄用；
    加速度與設定點限位改在設定點層夾。底盤同理：共用執行端的命令斜坡（本拍實際≈0.4·上一筆＋0.6·本筆）寫進等式；底盤跟隨參考的平移速度
    限 √(2·0.8·a_max·d_end)（d_end＝到視窗末參考位姿的距離），參考減速時底盤先煞（h21s–h24s 貼加速度上限衝過頭）。Holistic 的 QP 結構不變。框架的接觸停止核對、交接都以同一模型預測手臂，不用此模型時設定點與預測不一致
    （第 1–11 條的版本在替身 17 次內未能通過開門交接）。論文須揭露此變體借用了本研究的手臂設定點模型。
 13. MotM 架構（HOL_MOTM＝1；Burgess-Limerick 等，ICRA 2023，建立在 Holistic 上）：非接觸段（接近、抓取、持物、放盒）末端以 p_servo 伺服到
    參考視窗第 4 步（0.2 s 處，插入線上的近處點，相當於原作預抓→抓取）的位姿，不加參考前饋（取視窗末 1 s 處時直線切過插入線，
    碰到已拉開的抽屜把它推回、關抽屜閉爪夾空，m12s／m13s）；底盤沿共同路徑（第 11 條）。接觸段（開門、拉抽屜）MotM 原作沒有定義，沿用第 2、8 條。
 14. 意圖序列（HOL_SPCOMP 下）：框架在交接前以控制器回傳的序列推算交接狀態並預先規劃開門首段。Holistic 沒有預測；回傳序列改為
    「照參考追蹤」的意圖：底盤＝參考速度、手臂＝參考末端速度扣底盤貢獻後經阻尼偽逆的關節速度（再經一階延遲反算），第一列仍是本拍命令。
    只回減速延續時推算停在插入前，開門首段不可行、閉爪閘門不放行（m3s、m5s）。
 15. 關節定義的任務（HOL_SPCOMP 下）：底盤座標下的放盒／收臂段，框架給的是關節姿態參考（q_post），末端目標只是其正向運動學。
    Holistic 沒有姿態任務；只伺服末端會走不同關節路徑、收臂停在別的構型（m10s 0.276 rad）⇒ 這些段改為關節空間伺服 K·(q_ref−q)＋參考前饋，經同一設定點換算。
 16. E0 定案設定（11/30 起，run_e0h.sh）：HOLISTIC=1 HOL_SPCOMP=1 HOL_MOTM=1 HOL_K=4 HOL_ARR_MM=1.0 HOL_ARR_DEG=0.5 HOL_ARR_OUT_MM=2.0 HOL_ARR_OUT_DEG=1.0
    （p_servo 增益 4：MotM 伺服到 0.2 s 近處點時 1.5 收斂太慢；到達門檻 1.0 mm／0.5°、遲滯 2.0 mm／1.0°：關抽屜重夾需要更準的停位，m14s）。
    逐拍紀錄（HOL_LOG）改背景執行緒寫入：Isaac 試跑 426／427 控制拍內同步寫檔、整拍 71–102 ms 逾時（H 解算 4–6 ms）；不影響任何控制量。
    E0 結果：38/40 格成功（80 次嘗試）；任務失敗以底盤對茶几淨空核對為主（29 次）＝本條與第 6 條「無避障項」的直接後果，照實報告。
 17. 對照「底盤、手臂各自控制」（HOL_SPLIT＝1，12/27）：底盤速度固定為導航控制器（手臂保持）的解，QP 只解手臂；手臂把底盤當下的速度當已知量扣掉。
    兩邊同時在動，但底盤不會為了手調整、手臂伸不到時底盤也不知道。同類做法：Burgess-Limerick 等 2024（底盤反應式控制＋手臂另外伺服）；
    不是重現其底盤控制器。參考、感知、狀態機、停止核對與其他方法共用。
回傳格式同 GMPCResult：u_opt（本拍底盤）、u_arm_seq（第一列＝本拍手臂設定點速度；其後為自本拍以 a_arm·dt 有界減速到 0 的延續，
只供需要序列的呼叫端；執行端停止尾段核對照常）、delta_xi_all（同樣的減速延續）。
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import queue
import threading
import time

import numpy as np
import osqp
from scipy import sparse

import gmpc_wb_ramp as GR

K_SERVO = float(os.environ.get('HOL_K', '1.5'))          # p_servo 增益（原作 1.5）
Y_W = float(os.environ.get('HOL_Y', '0.01'))              # 關節速度權重 Y（原作 0.01）
K_EPS = float(os.environ.get('HOL_KEPS', '0.5'))          # 底盤朝向末端增益 k_ε（原作 0.5）
K_M = float(os.environ.get('HOL_KM', '1.0'))              # 可操作度梯度增益（原作 1）
W_BREF = float(os.environ.get('HOL_WB', '1.0'))           # 底盤跟隨共同底盤參考的權重（‖u_b−u_ref‖²；原作無此項，見檔頭第 11 條）
K_BREF = float(os.environ.get('HOL_KB', '1.0'))           # 底盤參考位姿誤差比例增益（1/s）
K_BREF_STILL = float(os.environ.get('HOL_KB_STILL', '3.0'))  # 參考靜止時的底盤位姿誤差增益（SPCOMP）
SPCOMP = os.environ.get('HOL_SPCOMP', '0') == '1'           # 變體：低階關節控制器用本研究設定點模型（τ＝phys_dt/α、靜態偏移 bias/α）把 q̇ 換成設定點（檔頭第 12 條）
SPLIT = os.environ.get('HOL_SPLIT', '0') == '1'             # 對照「底盤、手臂各自控制」：底盤照導航解，手臂自己伺服（檔頭第 17 條；預設關）
MOTM = os.environ.get('HOL_MOTM', '0') == '1'               # MotM 架構（Burgess-Limerick 2023，建立在 Holistic 上）：非接觸段末端伺服到視窗末參考（靜止抓取位姿）、不加前饋（檔頭第 13 條）
MOTM_LA = int(os.environ.get('HOL_MOTM_LA', '4'))           # MotM 伺服目標在參考視窗的步數（預設 4＝0.2 s）
RL_BASE = os.environ.get('RL_BASE', '')                       # 12/30 強化學習對手：底盤速度由訓練好的策略決定、手臂沿用本檔的反解（rl_base.py；預設空＝關）
RHO_I, RHO_S, XI_D = 0.9, 0.1, 1.0                         # 關節速度阻尼：影響距離、最小距離（rad）、增益（原作範例 pi=0.9, ps=0.1, gain=1）
E_MIN = float(os.environ.get('HOL_E_MIN', '0.01'))        # 離目標距離下限（m；避免 1/e 發散）
E_ARR = float(os.environ.get('HOL_E_ARR', '0.10'))        # 到達距離（原作 p_servo 到達門檻 0.1）：e ≤ E_ARR 時零空間線性項為 0
E_FADE = float(os.environ.get('HOL_E_FADE', '0.10'))      # 零空間線性項自 E_ARR＋E_FADE 起線性淡出到 E_ARR
D_MAX = 10.0                                              # 鬆弛上下限（原作 10）
ARR_IN = (float(os.environ.get('HOL_ARR_MM', '2.0')) * 1e-3, math.radians(float(os.environ.get('HOL_ARR_DEG', '1.0'))))                       # 到達停止（原作到達即停）：參考靜止且末端誤差 ≤2 mm、≤1° ⇒ 有界減速到 0 並保持
ARR_OUT = (float(os.environ.get('HOL_ARR_OUT_MM', '4.0')) * 1e-3, math.radians(float(os.environ.get('HOL_ARR_OUT_DEG', '2.0'))))                      # 遲滯：已到達時誤差超過 4 mm 或 2° 才恢復追蹤
ARR_STILL_N = 20                                          # 參考連續靜止 ≥20 拍（1 s）才可判到達
ARM_N = 6


def _yaw(X):
    return math.atan2(float(X[1, 0]), float(X[0, 0]))


def _B(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _manip(Kk, tcp, qf):
    _, J = GR.FastChain.of(Kk, tcp).fk_jac(qf)
    Ja = J[:, 3:9]
    return math.sqrt(max(float(np.linalg.det(Ja @ Ja.T)), 0.0))


def _manip_grad(Kk, tcp, qf, h=1e-4):
    g = np.zeros(ARM_N)
    for i in range(ARM_N):
        d = np.zeros(qf.size); d[3 + i] = h
        g[i] = (_manip(Kk, tcp, qf + d) - _manip(Kk, tcp, qf - d)) / (2 * h)
    return g


def _decel(u0, a, N):
    """自 u0 以每步 a 有界減速到 0 的序列（N×len(u0)），第一列＝u0。"""
    U = np.zeros((N, len(u0)))
    u = np.asarray(u0, float).copy()
    U[0] = u
    for k in range(1, N):
        u = u + np.clip(-u, -a, a)
        U[k] = u
    return U


_LG = None


class _Log:
    def __init__(self):
        p = os.environ.get('HOL_LOG')
        if not p and os.environ.get('RUN_ID'):
            d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'runs', os.environ['RUN_ID'])
            p = os.path.join(d, 'holistic.jsonl') if os.path.isdir(d) else None
        self.f = open(p, 'a', buffering=1) if p else None            # 行緩衝：替身／模擬結束時程序可能被收掉，不能留在緩衝區
        self.n = 0
        self.q = None
        if self.f is not None:
            self.f.write(json.dumps(dict(start=True, k=K_SERVO, y=Y_W, k_eps=K_EPS, k_m=K_M, e_arr=E_ARR, e_fade=E_FADE), separators=(',', ':')) + '\n')
            self.q = queue.SimpleQueue()                               # 11/30 Isaac 426／427：控制拍內 H 解算 4–6 ms、整拍 70–100 ms 逾時 ⇒ 寫檔移到背景執行緒（拍內只入佇列）
            threading.Thread(target=self._run, name='hol_log', daemon=True).start()

    def _run(self):
        while True:
            kw = self.q.get()
            try:
                self.f.write(json.dumps(kw, separators=(',', ':')) + '\n')
            except Exception:                                         # noqa: BLE001 — 紀錄失敗不影響控制
                pass

    def put(self, **kw):
        self.n += 1
        if self.q is not None:
            self.q.put(kw)


def _intent_seq(T_seq, J, th, xi_ref_win, qd0, ub0, arm, N, dt, va):
    """反應式控制器沒有預測；回傳「照參考追蹤」的意圖序列：第一列＝本拍實際命令；之後底盤＝參考速度，手臂＝參考末端速度扣掉底盤
    照參考的貢獻、經目前 Jacobian 阻尼偽逆換成關節速度，再經一階延遲反算成設定點速度。只供框架推算交接狀態與規劃，不進本拍命令。"""
    Jb = J[:, :3] @ _B(th)
    Ja = J[:, 3:9]
    Jp = Ja.T @ np.linalg.inv(Ja @ Ja.T + 1e-4 * np.eye(6))
    tau = float(arm['model'].phys_dt) / np.asarray(arm['model'].alpha, float)
    xr = np.asarray(xi_ref_win, float)
    U_b = np.zeros((N, 3)); U_a = np.zeros((N, ARM_N))
    U_b[0], U_a[0] = ub0, qd0
    dq_prev = None
    for k in range(1, N):
        Tk, Tk1 = T_seq[k], T_seq[min(k + 1, len(T_seq) - 1)]
        v_ee = np.r_[(Tk1[:3, 3] - Tk[:3, 3]) / dt, GR._rot_err_world(Tk[:3, :3], Tk1[:3, :3]) / dt]
        U_b[k] = xr[min(k, len(xr) - 1)]
        dq = Jp @ (v_ee - Jb @ U_b[k])
        u = dq if dq_prev is None else dq + tau * (dq - dq_prev) / dt
        U_a[k] = np.clip(u, -va, va)
        dq_prev = dq
    return U_a, U_b


def holistic_solve(mpc, orig, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, xi_prev2=None, cost_ref=None, u0_rows=None):
    cfg = mpc.cfg
    N, dt = int(cfg.N), float(cfg.dt)
    w0 = time.perf_counter()
    r_hold = orig(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=obstacles, arm={'mode': 'hold'}, xi_prev2=xi_prev2, cost_ref=cost_ref, u0_rows=u0_rows)
    global _LG
    if _LG is None:
        _LG = _Log()
    lg = _LG                                                        # 模組層級（不掛在求解器上：開門執行層會 deepcopy 求解器，檔案物件不能複製）

    def _fb(why, extra=None):
        U_s, ck = GR.arm_stop_sequence(arm, N, dt)
        lg.put(t=round(time.time(), 3), fb=why, **(extra or {}))
        return dataclasses.replace(r_hold, arm_mode='active', u_arm_seq=U_s,
                                   arm_check=dict(fallback=why, failed=not ck['verified'], seq_consistent=False, arm_decel_valid=bool(ck['verified']),
                                                  base_as_is=bool(r_hold.accept_action == 'as_is'), finite=True, max_violation=max(ck['violations'].values()),
                                                  solver='holistic', note='Holistic 退回：hold 底盤解＋手臂有界減速'))
    if r_hold.accept_action == 'brake':
        return _fb('base_brake')
    Kk, tcp = arm['K'], arm.get('tcp', 'link_tcp')
    rel = bool(arm.get('tcp_rel_base'))
    T_seq = np.asarray(arm['T_seq'], float)
    q_a = np.asarray(arm['q_arm'], float)
    s_a = np.asarray(arm['s_arm'], float)
    th = _yaw(X_now)
    xb = np.zeros(3) if rel else np.array([float(X_now[0, 2]), float(X_now[1, 2]), th])
    qf = np.r_[xb, q_a]
    Tc, J = GR.FastChain.of(Kk, tcp).fk_jac(qf)
    T0, T1, TN = T_seq[0], T_seq[1], T_seq[-1]
    e_s = np.r_[T0[:3, 3] - Tc[:3, 3], GR._rot_err_world(Tc[:3, :3], T0[:3, :3])]
    nu_ff = np.r_[(T1[:3, 3] - T0[:3, 3]) / dt, GR._rot_err_world(T0[:3, :3], T1[:3, :3]) / dt]
    nu = nu_ff + K_SERVO * e_s
    if MOTM and arm.get('contact_tube') is None:                     # MotM：目標是物件抓取位姿（世界座標靜止），底盤沿自己的路徑走、手臂伺服到目標；不追事先排時間的接近參考（h14s–h26s 參考減速時衝過頭）
        Tg = T_seq[min(MOTM_LA, len(T_seq) - 1)]                     # 伺服目標取參考視窗第 MOTM_LA 步（0.2 s 處、插入線上的近處點）：取視窗末（1 s）時直線切過插入線、碰到已拉開的抽屜把它推回，關抽屜閉爪夾空（m12s、m13s）
        e_g = np.r_[Tg[:3, 3] - Tc[:3, 3], GR._rot_err_world(Tc[:3, :3], Tg[:3, :3])]
        nu = K_SERVO * e_g
    et = max(float(np.abs(TN[:3, 3] - Tc[:3, 3]).sum()), E_MIN)
    still = float(np.linalg.norm(TN[:3, 3] - T0[:3, 3])) < 1e-4 and float(np.linalg.norm(GR._rot_err_world(T0[:3, :3], TN[:3, :3]))) < 1e-3
    ep_, er_ = float(np.linalg.norm(e_s[:3])), float(np.linalg.norm(e_s[3:]))
    hst = mpc.__dict__.setdefault('_hol_st', {}).setdefault('c' if arm.get('contact_tube') is not None else 'n', {})   # 內部狀態依接觸／非接觸分開：開門試算與抓門把共用同一求解器物件，共用狀態會互相污染（m3s–m7s）
    was = bool(hst.get('arr', False))
    hst['still_n'] = (int(hst.get('still_n', 0)) + 1) if still else 0   # 參考連續靜止拍數
    arr = still and ((hst['still_n'] >= ARR_STILL_N and ep_ <= ARR_IN[0] and er_ <= ARR_IN[1]) or (was and ep_ <= ARR_OUT[0] and er_ <= ARR_OUT[1]))
    if arr and SPCOMP and not rel and W_BREF > 0.0:                 # 底盤還沒到區域規劃站位（離參考位姿 >1 cm）不算到達：否則到達停止連底盤一起停在半路
        Tb0 = np.linalg.inv(np.asarray(X_now, float)) @ np.asarray(X_ref_win[0], float)
        if math.hypot(float(Tb0[0, 2]), float(Tb0[1, 2])) > 0.01:
            arr = False
    hst['arr'] = arr
    # 決策 x = [u_b(3), q̇(6), δ(6)]
    nx = 3 + ARM_N + 6
    Jb = np.zeros((6, 3)) if rel else J[:, :3] @ _B(th)
    rw = getattr(cfg, 'cmd_ramp_w', None)
    if SPCOMP and rw is not None and not rel:                         # 變體：共用執行端的底盤命令斜坡（本拍實際≈w_old·上一筆＋w_new·本筆）寫進等式（h21s 底盤減速時實際快於命令、夾爪被推近橫桿）
        w_old, w_new = (float(v) for v in rw)
        nu = nu - Jb @ (w_old * np.asarray(xi_prev, float))
        Jb = Jb * w_new
    Aeq = np.hstack([Jb, J[:, 3:9], np.eye(6)])
    Qd = np.r_[np.full(3, Y_W / et), np.full(ARM_N, Y_W), np.full(6, 1.0 / et)]
    if SPCOMP and arm.get('contact_tube') is not None:              # 閉鏈接觸（開門）：鬆弛權重取最大 1/E_MIN（開門參考 1 s 後在 0.3 m 外 ⇒ 1/e 小、末端可偏離參考，外殼貼把手橫桿，m11s 4.9 mm＜5 mm）
        Qd[9:] = 1.0 / E_MIN
    c = np.zeros(nx)
    w_ns = float(np.clip((et - E_ARR) / max(E_FADE, 1e-6), 0.0, 1.0))   # 到達淡出：原作到達即停止；本任務到達後還要閉爪／拉門 ⇒ 近目標只做末端追蹤
    if arm.get('contact_tube') is not None:                         # 閉鏈接觸（開門：夾住把手沿門弧）⇒ 零空間項為 0（原作沒有接觸操作；h9s 開門首段規劃因自我運動不可行）
        w_ns = 0.0
    if w_ns > 0.0:
        c[3:9] = -w_ns * K_M * _manip_grad(Kk, tcp, qf)
        if not rel:
            pb = _B(th).T @ (Tc[:3, 3] - np.r_[xb[:2], 0.0])
            c[2] = -w_ns * K_EPS * math.atan2(float(pb[1]), float(pb[0]))
    if not rel and W_BREF > 0.0:                                     # 共同底盤參考（導航路徑／抓取站位／開門底盤序列）：到下一拍參考位姿的本體速度
        Tr = np.linalg.inv(np.asarray(X_now, float)) @ np.asarray(X_ref_win[0], float)   # 參考位姿在本體座標的誤差
        kb_ = K_BREF_STILL if (still and SPCOMP) else K_BREF                # 參考靜止（插入／閉爪站位）時加大增益，讓底盤趁夾爪未閉時收斂到區域規劃站位（m8s 底盤離首段起點 145 mm、交接可操作度不可行）
        u_ref = np.asarray(xi_ref_win[0], float) + kb_ * np.array([Tr[0, 2], Tr[1, 2], math.atan2(Tr[1, 0], Tr[0, 0])])   # 參考速度前饋＋位姿誤差比例（h13s：一步到位的換算＝增益 20，輪加速度超限）
        if SPCOMP:                                                   # 變體：依「剩餘距離能否在加速度上限內煞住」限底盤跟隨速度 v ≤ √(2·a·d)（h21s–h24s 參考減速時底盤貼加速度上限停不下、夾爪衝過頭）
            Te = np.linalg.inv(np.asarray(X_now, float)) @ np.asarray(X_ref_win[-1], float)
            d_end = float(math.hypot(Te[0, 2], Te[1, 2]))
            a_b = 0.8 * float(np.min(np.asarray(cfg.a_max, float)[:2]))
            v_cap = math.sqrt(2.0 * a_b * d_end)
            vt = float(np.linalg.norm(u_ref[:2]))
            if vt > v_cap:
                u_ref[:2] *= v_cap / vt
        w_b = W_BREF if MOTM else ((W_BREF if SPCOMP else 0.0) if still else W_BREF * float(np.clip(et / 0.2, 0.0, 1.0)))   # MotM：底盤全程沿路徑到站位（手臂伺服靜止目標，不再有追減速參考而衝過頭的問題；m9s 淡出後底盤到閉爪仍未到站）   # 遠處跟站位、近目標淡出讓底盤幫最後一段、參考靜止（閉爪／確認）時不拉（h14s–h16s 三種固定權重各撞不同限制）
        Qd[:3] += 2.0 * w_b
        c[:3] += -2.0 * w_b * u_ref
    # 底盤框：速度框（呼叫端已套階段框）∩ 對上一筆加速度框；rel ⇒ 固定為導航 hold 解
    up_b = np.asarray(xi_prev, float)
    if rel or SPLIT:                                                  # SPLIT：底盤照導航解，不參與末端任務
        lb_b = ub_b = np.asarray(r_hold.u_opt, float)
    else:
        da_b = np.asarray(cfg.a_max, float) * dt
        lb_b = np.maximum(np.asarray(cfg.u_min, float), up_b - da_b)
        ub_b = np.minimum(np.asarray(cfg.u_max, float), up_b + da_b)
        bad = lb_b > ub_b
        lb_b[bad] = ub_b[bad] = np.clip(up_b[bad], np.asarray(cfg.u_min, float)[bad], np.asarray(cfg.u_max, float)[bad])
    if RL_BASE and not rel:                                          # 強化學習對手：底盤由策略給，套同一組速度／加速度框與輪級限制
        import rl_base as _RL
        Xr_ = np.array([[X_[0, 2], X_[1, 2], _yaw(X_)] for X_ in np.asarray(X_ref_win, float)])
        v_ = hst.get('v')
        u_rl = _RL.act(Kk, tcp, qf, np.asarray(arm['u_arm_prev'] if v_ is None else v_, float), up_b, T_seq, Xr_, obstacles, lb_b, ub_b, dt, mpc.__dict__.setdefault('_rl_st', {}), phi=arm.get('leaf_phi'), shut=arm.get('shut'))
        Wm_ = GR.wheel_matrix(cfg)
        dw_ = float(np.abs(Wm_ @ (u_rl - up_b)).max()) / float(cfg.wheel_radius); la_ = 0.95 * float(cfg.wheel_a_max) * dt
        if dw_ > la_ > 0:
            u_rl = up_b + (u_rl - up_b) * (la_ / dw_)
        wm_ = float(np.abs(GR.wheel_speeds(u_rl, cfg)).max())
        if wm_ > float(cfg.wheel_w_max) > 0:
            u_rl = u_rl * (float(cfg.wheel_w_max) / wm_)
        lb_b = ub_b = u_rl
    # 手臂框：速度框 ∩ 加速度框 ∩ 設定點限位 ∩ 關節速度阻尼（實測角）
    va, da = float(arm['v_arm']), float(arm['a_arm']) * dt
    up_a = np.asarray(arm['u_arm_prev'], float)
    lo_j = np.asarray(arm['lo'], float) + float(arm['margin'])
    hi_j = np.asarray(arm['hi'], float) - float(arm['margin'])
    lb_sp = np.maximum.reduce([np.full(ARM_N, -va), up_a - da, (lo_j - s_a) / dt])   # 設定點速度命令的框
    ub_sp = np.minimum.reduce([np.full(ARM_N, va), up_a + da, (hi_j - s_a) / dt])
    if SPCOMP and arm.get('contact_tube') is not None:              # 接觸段（開門）關節速度變化上限＝設定點加速度框／(1＋τ/dt)：經超前放大後仍在設定點框內，起步平順（m2s 開門起步一拍飽和、IK 失敗；m3s 拿掉超前則推演落後 10 cm）；非接觸段不限（m4s–m6s 全程限制使接近段手臂構型不同、開門首段預測 IK 走到別的分支而不可行）
        tau_ = float(arm['model'].phys_dt) / np.asarray(arm['model'].alpha, float)
        v_ = hst.get('v')
        v_ = np.asarray(up_a, float) if v_ is None else np.asarray(v_, float)
        dq_ = da / (1.0 + tau_ / dt)
        lb_a = np.maximum(np.full(ARM_N, -va), np.minimum(v_ - dq_, va))
        ub_a = np.minimum(np.full(ARM_N, va), np.maximum(v_ + dq_, -va))
    elif SPCOMP:
        lb_a, ub_a = np.full(ARM_N, -va), np.full(ARM_N, va)
    else:
        lb_a, ub_a = lb_sp.copy(), ub_sp.copy()

    def sp_cmd(qdj):                                                # 關節速度 → 設定點速度命令（SPCOMP 時經設定點模型；否則原樣）
        if not SPCOMP:
            return qdj
        mdl = arm['model']
        tau = float(mdl.phys_dt) / np.asarray(mdl.alpha, float)
        v = hst.get('v')                                              # 手臂關節速度估計（設定點速度經一階延遲；用實際下達的命令更新）
        v = np.asarray(up_a, float).copy() if v is None else np.asarray(v, float)
        u = np.asarray(qdj, float) + tau * (np.asarray(qdj, float) - v) / dt   # 一階延遲反算：超前項對「估計實際速度」而非上一拍想要的速度（h23s：命令被夾後超前補過頭、手臂提早停）
        u = np.clip(u, lb_sp, np.maximum(lb_sp, ub_sp))
        hst['v'] = v + (1.0 - np.exp(-dt / tau)) * (u - v)
        return u
    rl, ru = q_a - lo_j, hi_j - q_a
    dl = rl < RHO_I
    lb_a[dl] = np.maximum(lb_a[dl], -XI_D * (rl[dl] - RHO_S) / (RHO_I - RHO_S))
    du = ru < RHO_I
    ub_a[du] = np.minimum(ub_a[du], XI_D * (ru[du] - RHO_S) / (RHO_I - RHO_S))
    if SPCOMP:                                                      # 關節速度變化上限與限位阻尼衝突時以阻尼（安全）為準（起始姿勢 j3 已在阻尼區：阻尼下限 >0 大於變化上限 ⇒ 不可行）
        bad = lb_a > ub_a
        ub_a[bad] = lb_a[bad]
        bad = ub_a < lb_a
        lb_a[bad] = ub_a[bad]
    if (lb_a > ub_a + 1e-9).any():
        return _fb('arm_box_infeasible', dict(lb=np.round(lb_a, 4).tolist(), ub=np.round(ub_a, 4).tolist()))
    if SPCOMP and rel and arm.get('q_post') is not None:             # 關節定義的任務（底盤座標下的放盒／收臂，參數帶關節姿態參考 q_post）：關節空間伺服＋參考前饋（m10s 只伺服末端、收臂停在別的構型 0.276 rad）
        Qp = np.asarray(arm['q_post'], float).reshape(-1, ARM_N)
        q1 = Qp[0]; q2 = Qp[min(1, len(Qp) - 1)]
        qd_j = np.clip(K_SERVO * (q1 - q_a) + (q2 - q1) / dt, -va, va)
        qd = sp_cmd(qd_j)
        u_b = np.asarray(r_hold.u_opt, float)
        U_arm = _decel(qd, da, N); U_b = _decel(u_b, np.asarray(cfg.a_max, float) * dt, N)
        lg.put(t=round(time.time(), 3), rel=True, joint_task=True, ej=round(float(np.abs(q1 - q_a).max()), 4), qd=np.round(qd, 3).tolist(), ms=round((time.perf_counter() - w0) * 1e3, 2))
        return dataclasses.replace(r_hold, u_opt=u_b, delta_xi_all=U_b - np.asarray(xi_ref_win, float)[:N], status='solved', arm_mode='active', u_arm_seq=U_arm,
                                   arm_check=dict(fallback=None, failed=False, seq_consistent=True, finite=True, max_violation=0.0, solver='holistic', joint_task=True, hold_status=r_hold.status))
    if arr:                                                         # 到達停止：不解 QP；底盤與手臂在加速度框內減速到 0 並保持
        qd = sp_cmd(np.zeros(ARM_N)) if SPCOMP else np.clip(up_a + np.clip(-up_a, -da, da), lb_a, ub_a)   # SPCOMP：關節目標速度 0（設定點拉到保持目前實測位置）
        u_b = np.asarray(r_hold.u_opt, float) if (rel or SPLIT) else np.clip(up_b + np.clip(-up_b, -np.asarray(cfg.a_max, float) * dt, np.asarray(cfg.a_max, float) * dt), lb_b, ub_b)
        U_arm = _decel(qd, da, N); U_b = _decel(u_b, np.asarray(cfg.a_max, float) * dt, N)
        lg.put(t=round(time.time(), 3), rel=rel, arr=True, e=round(ep_, 4), er=round(er_, 4), ub=np.round(u_b, 3).tolist(), qd=np.round(qd, 3).tolist(), ms=round((time.perf_counter() - w0) * 1e3, 2))
        return dataclasses.replace(r_hold, u_opt=u_b, delta_xi_all=U_b - np.asarray(xi_ref_win, float)[:N], status='solved', arm_mode='active', u_arm_seq=U_arm,
                                   arm_check=dict(fallback=None, failed=False, seq_consistent=True, finite=True, max_violation=0.0, solver='holistic', arrived=True, hold_status=r_hold.status))
    lb = np.r_[lb_b, lb_a, np.full(6, -D_MAX)]
    ub = np.r_[ub_b, ub_a, np.full(6, D_MAX)]
    A = sparse.vstack([sparse.csc_matrix(Aeq), sparse.eye(nx, format='csc')], format='csc')
    l_ = np.r_[nu, lb]
    u_ = np.r_[nu, ub]
    P = sparse.diags(Qd, format='csc')
    pr = osqp.OSQP()
    pr.setup(P=P, q=c, A=A, l=l_, u=u_, verbose=False, eps_abs=1e-7, eps_rel=1e-7, polish=True, max_iter=8000)
    res = pr.solve()
    st = str(res.info.status)
    x = res.x
    if st != 'solved' or x is None or not np.isfinite(x).all():
        return _fb('holistic_not_solved', dict(status=st))
    u_b = np.clip(x[:3], lb_b, ub_b)                                # OSQP 解在框內至容差；夾回原框
    qd_j = np.clip(x[3:9], lb_a, ub_a)
    qd = sp_cmd(qd_j)
    act = 'as_is'
    if not rel and not SPLIT:                                       # 共同硬體限制：輪加速度（對上一筆命令的變化量等比縮放；WB-MPC 在求解器內含輪級列）
        Wm = GR.wheel_matrix(cfg)
        dwm = float(np.abs(Wm @ (u_b - up_b)).max()) / float(cfg.wheel_radius)   # 輪角速度變化（r·ω＝W·u）
        lim_a = 0.95 * float(cfg.wheel_a_max) * dt                   # 留 5%（執行端核對同上限，h13s 超 1%）
        if dwm > lim_a > 0:
            u_b = up_b + (u_b - up_b) * (lim_a / dwm)
            act = 'wheel_acc_scaled'
    if not rel and not SPLIT:
        w = GR.wheel_speeds(u_b, cfg)
        wm = float(np.abs(w).max())
        if wm > float(cfg.wheel_w_max) > 0:
            u_b = u_b * (float(cfg.wheel_w_max) / wm)
            act = 'wheel_scaled'
    U_arm = _decel(qd, da, N)
    U_b = _decel(u_b, np.asarray(cfg.a_max, float) * dt, N)
    if SPCOMP and not rel:                                           # 意圖序列（框架在交接前用控制器回傳序列推算交接狀態；只回減速延續時推算停在插入前，開門首段從錯的起點規劃而不可行，m3s／m5s）
        U_arm, U_b = _intent_seq(T_seq, J, th, xi_ref_win, qd, u_b, arm, N, dt, va)
    xr = np.asarray(xi_ref_win, float)[:N]
    ms = (time.perf_counter() - w0) * 1e3
    lg.put(t=round(time.time(), 3), rel=rel, et=round(et, 4), wns=round(w_ns, 3), e=round(float(np.linalg.norm(e_s[:3])), 4), er=round(float(np.linalg.norm(e_s[3:])), 4),
           dn=round(float(np.linalg.norm(x[9:])), 4), ub=np.round(u_b, 3).tolist(), qd=np.round(qd, 3).tolist(), qdj=np.round(qd_j, 3).tolist(),
           nu=round(float(np.linalg.norm(nu[:3])), 4), nuff=round(float(np.linalg.norm(nu_ff[:3])), 4),
           ev=np.round(e_s[:3], 4).tolist(), dref=np.round((TN[:3, 3] - T0[:3, 3]), 4).tolist(), vff=np.round(nu_ff[:3], 4).tolist(), pb=[round(float(X_now[0, 2]), 4), round(float(X_now[1, 2]), 4)], wb=round(float(locals().get('w_b', 0.0)), 3), act=act, ms=round(ms, 2))
    return dataclasses.replace(r_hold, u_opt=u_b, delta_xi_all=U_b - xr, status='solved', arm_mode='active', u_arm_seq=U_arm,
                               accept_action=(r_hold.accept_action if (rel or SPLIT) else act),
                               arm_check=dict(fallback=None, failed=False, seq_consistent=True, finite=True, max_violation=0.0, solver='holistic',
                                              et=et, slack=float(np.linalg.norm(x[9:])), hold_status=r_hold.status))


class HolisticGMPC(GR.GMPC):
    """共用求解器的 Holistic 版：只覆寫 solve（手臂作用模式 → Holistic；hold／純導航／內層呼叫 → 原 GMPC）。
    用子類別而不是替換實例屬性：開門執行層會 deepcopy 求解器，子類別的方法會正確綁定到副本（副本的 cfg 速度框才會生效）。"""

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, xi_prev2=None, cost_ref=None, u0_rows=None):
        if arm is None or arm.get('mode') != 'active' or arm.get('_inner'):
            return GR.GMPC.solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=obstacles, arm=arm, xi_prev2=xi_prev2, cost_ref=cost_ref, u0_rows=u0_rows)

        def orig(*a, **kw):
            return GR.GMPC.solve(self, *a, **kw)
        return holistic_solve(self, orig, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, xi_prev2, cost_ref, u0_rows)


def wrap(mpc):
    """把共用求解器換成 Holistic 版（改類別；重複呼叫無作用）。"""
    if not isinstance(mpc, HolisticGMPC):
        mpc.__class__ = HolisticGMPC
    return mpc
