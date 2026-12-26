#!/usr/bin/env python3
"""後續研究 B：W-GMPC 權重倍率（包裝住宅任務全身求解核心 GMPC.solve；只在 B_W 有設時由 world_d2_node 在 fork 控制工作程序之前安裝）。
B_W＝'kq,kb,ka,kw'（正數；1,1,1,1＝原權重）：
  kq：底盤追蹤 Q、Qf（越大底盤越貼導航參考）
  kb：底盤命令 R、平順 S（越大底盤越不愛動）
  ka：手臂命令 w_a、平順 w_s（越大手臂越不愛動 ⇒ 伸展多交給底盤）
  ks：（可選，第五個數字）只放大平順 w_s；給了就不再跟著 ka（12/26：平順但不變懶）
  kw：姿態引導 w_q（只在呼叫端有給 q_post 時有作用）
只改目標函數權重，限制（速度／加速度／輪級／CBF／淨空）全部不動 ⇒ QP 仍凸、可行域相同。
求解器每次呼叫都重讀 cfg.Q／Qf／R／S（gmpc_wb_ramp.GMPC.solve），所以每次呼叫前換、呼叫後還原即可。

段落策略 B_W_POLICY＝'drive=kq,kb,ka,kw;reach=…;carry=…'（缺的組＝B_W 或 1,1,1,1）：
  依控制器目前段落分組換倍率（工作程序每拍把模式／段落寫進 CTX；door_ahead_exec），換組時在對數空間 RAMP_CALLS 次呼叫（約 0.5 s）內線性過渡。
  drive：穿門 DRIVE、取物 RETURN（手臂保持，只有 kq、kb 有作用）
  reach：取物 APPROACH／展開／對齊＋閉爪、確認、抬起、確認抬起（夾取段）
  carry：放盒（BIN_*）與持物（CARRY）
  其餘段落（開門、抽屜…）＝預設組。"""
import os
import sys

import numpy as np

KEYS = ('kq', 'kb', 'ka', 'kw')
LO, HI = 0.1, float(os.environ.get('B_W_HI', '10.0'))               # 倍率夾在 [0.1, 10]；12/19 B_W_HI 可放寬上限（ka 再搜尋 12.5–20），預設 10＝原行為


def parse(s):
    v = [float(x) for x in str(s).split(',')]
    if len(v) not in (len(KEYS), len(KEYS) + 1):
        raise ValueError('B_W 要 %d 個倍率（%s），可再加第五個 ks：%r' % (len(KEYS), ','.join(KEYS), s))
    m = {k: float(np.clip(x, LO, HI)) for k, x in zip(KEYS, v)}
    if len(v) > len(KEYS):                                            # 12/26 第五個 ks：手臂「動作變化」w_s 另設（沒給＝同 ka，原行為）。ka 同時放大速度 w_a 與變化 w_s ⇒ 要平順就變懶、合爪時車子走不動
        m['ks'] = float(np.clip(v[len(KEYS)], LO, HI))
    return m


MULT = parse(os.environ['B_W']) if os.environ.get('B_W') else None
STATS = dict(calls=0, arm_active=0, wq=0)
CTX = dict(mode=None, phase=None)                                     # 工作程序每拍寫入（段落策略用）
RAMP_CALLS = int(os.environ.get('B_W_RAMP', '10'))
ONCE = os.environ.get('B_W_ONCE', '0') == '1'                       # 12/15 更正：手臂作用模式時 GMPC.solve 會遞迴呼叫 self.solve（底盤保持解＋耦合問題），原包裝每層都再乘一次
                                                                     # ⇒ 作用模式（取物 APPROACH～VERIFY、CARRY、收臂）實際倍率＝名目²，保持模式（穿門 DRIVE）＝名目。
                                                                     # B_W_ONCE=1：只在最外層套一次（內層沿用已縮放的 cfg 與 arm）、排程只按外層呼叫前進。預設 0＝12/15 搜尋用的原語意（勿中途改）。
_DEPTH = [0]
RL_ON = bool(os.environ.get('RL_LOG') or os.environ.get('RL_POLICY'))   # 強化學習執行端（rl_actor.py）：倍率由策略給；語意固定 B_W_ONCE
RL4_ON = os.environ.get('RL4', '0') == '1'                             # 12/18 rl_4 分階段速度決策（rl4_phase.py）；權重仍由 B_W／RL 決定
_RL4 = None
if RL_ON:
    ONCE = True
GROUPS = ('drive', 'reach', 'carry', 'reach_cyl', 'reach_marker', 'carry_cyl', 'carry_marker', 'lift_cyl', 'lift_marker')   # 12/20 依物品分組（可選；沒給就同 reach／carry＝原行為）


def parse_policy(s):
    P = {}
    for it in str(s).split(';'):
        it = it.strip()
        if not it:
            continue
        g, v = it.split('=', 1)
        if g.strip() not in GROUPS:
            raise ValueError('B_W_POLICY 組名要是 %s：%r' % (GROUPS, g))
        P[g.strip()] = parse(v)
    return P


POLICY = parse_policy(os.environ['B_W_POLICY']) if os.environ.get('B_W_POLICY') else None


OBJ_ONLY = os.environ.get('B_W_OBJ_ONLY', '0') == '1'               # 12/16 分任務查表：reach／carry 只在夾物品（圓柱 cyl、筆 marker）時套；抓把手（抽屜把手、回程門把）
                                                                     # 用同一取物控制器、段落名相同，預設語意會被當成 reach ⇒ 套到茶几調的倍率（開門段實測 F 抓門把 0/6）。CTX['obj'] 由 door_ahead_exec 每拍寫入。預設 0＝原語意。


def group_of(mode, phase):
    ph = str(phase or '')
    if ph in ('DRIVE', 'RETURN'):
        return 'drive'
    if OBJ_ONLY and CTX.get('obj') not in ('cyl', 'marker'):
        return None
    if mode == 'pick' and (ph in ('APPROACH', 'UNFOLD', 'ALIGN', 'CLOSE', 'CONFIRM', 'LIFT', 'VERIFY')):
        return 'reach'
    if mode == 'pick' and (ph.startswith('BIN_') or ph == 'CARRY'):
        return 'carry'
    return None


class _Sched:
    """段落策略的倍率排程：換組 ⇒ 對數空間 RAMP_CALLS 次呼叫內線性過渡。"""
    def __init__(self, P, base):
        self.P, self.base = P, base
        self.g, self.cur, self.frm, self.k = 'init', None, None, 0

    def target(self, g):
        return self.P.get(g) or self.base

    def __call__(self):
        g = group_of(CTX.get('mode'), CTX.get('phase'))
        if g == 'reach' and CTX.get('phase') in ('LIFT', 'VERIFY') and ('lift_%s' % CTX.get('obj')) in self.P:   # 12/25 夜：抬起另設（可選；沒給＝同 reach_*）。筆的伸手段 ka 5 會讓底盤飄 2.5 cm、手差停在 5 mm 門檻邊（a14_C14_s1 失敗），抬起段 ka 5 則較平順
            g = 'lift_%s' % CTX.get('obj')
        elif g in ('reach', 'carry') and ('%s_%s' % (g, CTX.get('obj'))) in self.P:   # 12/20 依物品分組：圓柱與抽屜內的筆分開設（高 ka 讓筆接近不到位）
            g = '%s_%s' % (g, CTX.get('obj'))
        tg = self.target(g)
        if self.cur is None:
            self.cur, self.g = dict(tg), g
            return self.cur
        if g != self.g:
            self.g, self.frm, self.k = g, dict(self.cur), 0
            STATS['switch'] = STATS.get('switch', 0) + 1
        if self.frm is not None:
            self.k += 1
            a = min(1.0, self.k / max(RAMP_CALLS, 1))
            self.cur = {k: float(np.exp((1 - a) * np.log(self.frm[k]) + a * np.log(tg[k]))) for k in KEYS}
            if 'ks' in self.frm or 'ks' in tg:
                self.cur['ks'] = float(np.exp((1 - a) * np.log(self.frm.get('ks', self.frm['ka'])) + a * np.log(tg.get('ks', tg['ka']))))
            if a >= 1.0:
                self.frm = None
        else:
            self.cur = dict(tg)
        return self.cur


def scaled_arm(arm, m):
    if arm is None or arm.get('mode') != 'active':
        return arm
    a = dict(arm)
    for k_ in ('w_a', 'w_s'):
        if k_ in a:
            a[k_] = float(a[k_]) * (m['ka'] if k_ == 'w_a' else m.get('ks', m['ka']))
    if a.get('q_post') is not None and float(a.get('w_q', 0.0)) > 0.0:
        a['w_q'] = float(a['w_q']) * m['kw']
        STATS['wq'] += 1
    STATS['arm_active'] += 1
    return a


def install(mult=None):
    import gmpc_wb_ramp as GW
    if getattr(GW.GMPC.solve, '_b_weight', False):
        return
    m0 = mult or MULT
    if m0 is None and POLICY is None and not RL_ON and not RL4_ON:
        return
    global _RL4
    if RL4_ON and _RL4 is None:
        try:
            from b_weight import rl4_phase as _R4
        except ImportError:
            import rl4_phase as _R4
        _RL4 = _R4
    sched = None if POLICY is None else _Sched(POLICY, m0 or dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0))
    actor = None
    if RL_ON:
        try:                                                          # 12/16 實跑發現：世界節點以 b_weight.weights 匯入，b_weight 不在 sys.path ⇒ 裸 import 失敗
            from b_weight import rl_actor as _RA
        except ImportError:
            import rl_actor as _RA
        actor = _RA.Actor(CTX)
        actor.govern = speed_govern                                   # 12/16 RL_SPEED：速度比例由同一個決策設定
    orig = GW.GMPC.solve

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, **kw):
        if ONCE and _DEPTH[0] > 0:                                    # 內層（底盤保持解、耦合問題）：cfg 與 arm 已在外層縮放過
            STATS['inner'] = STATS.get('inner', 0) + 1
            return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
        m = actor(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, group_of) if actor is not None else (m0 if sched is None else sched())
        if m is None:                                                 # 12/18 只開 RL4（沒給 B_W）⇒ 原倍率
            m = dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0)
        if _RL4 is not None:                                          # 12/18 rl_4：障礙物觀測＋放盒／收臂決策掛點（控制工作程序內）
            _RL4.observe(X_now, xi_prev, obstacles)
            _PK = sys.modules.get('door_pick_ctrl')
            if _PK is not None and getattr(_PK, 'PHASE_HOOK', 'x') is None:
                _PK.PHASE_HOOK = _RL4.phase_hook
        STATS['calls'] += 1
        if STATS['calls'] in (1, 1000) or STATS['calls'] % 5000 == 0:       # 確認包裝在控制工作程序內生效（印到世界節點紀錄）
            print('[b_weight] pid=%d calls=%d mult=%s ctx=%s stats=%s' % (os.getpid(), STATS['calls'], {k: round(v, 3) for k, v in m.items()}, CTX, STATS), flush=True)
        c = self.cfg
        sv = (c.Q, c.Qf, c.R, c.S)
        try:
            c.Q, c.Qf = np.asarray(sv[0], float) * m['kq'], np.asarray(sv[1], float) * m['kq']
            c.R, c.S = np.asarray(sv[2], float) * m['kb'], np.asarray(sv[3], float) * m['kb']
            _DEPTH[0] += 1
            try:
                return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, scaled_arm(arm, m), **kw)
            finally:
                _DEPTH[0] -= 1
        finally:
            c.Q, c.Qf, c.R, c.S = sv

    solve._b_weight = True
    solve._orig = orig
    GW.GMPC.solve = solve


# ── 12/16 速度（Howard「速度開放到輪級限制，RL 學權重跟車速」）──────────────────────────────
# 硬限制（不給 RL）：輪級 λ、求解器關節界、CBF／Shield／淨空；以下是軟體速度上限，RL 在 [下限, 1]×硬體上限之間選（rl_actor，RL_SPEED=1）。
#   底盤比例 f_b：抓取點／抓取線速度（監督選位最高檔再裁到 f_b·V_HW）、放盒中底盤框 BIN_V、收臂中底盤框 STOW_V
#   手臂比例 f_a：放盒／放盒收臂關節峰速 BIN_QD、穿門收臂關節峰速 STOW_QD
# 控制器在段落開始時才讀這些模組變數（door_pick_ctrl._bin_start、door_pass_ctrl 收臂）⇒ 每次決策改模組變數即可。
SPEED_ON = os.environ.get('RL_SPEED', '0') == '1'
V_HW = float(os.environ.get('SPD_V_HW', '0.2775'))                    # 輪級推導單軸上限（硬體分析表）
QD_HW = float(os.environ.get('SPD_QD_HW', '3.0'))                     # Lite 6 手冊 180°/s＝3.14 rad/s，留 5%


def speed_govern(f_b, f_a):
    import sys
    CTX['f_b'], CTX['f_a'] = float(f_b), float(f_a)
    PK, DP = sys.modules.get('door_pick_ctrl'), sys.modules.get('door_pass_ctrl')
    if PK is not None:
        PK.BIN_V, PK.BIN_QD = f_b * V_HW, f_a * QD_HW
    if DP is not None:
        DP.STOW_V, DP.STOW_QD = f_b * V_HW, f_a * QD_HW


def speed_packet(pa):
    """取物封包到控制器時（door_ahead_exec）：抓取點／抓取線速度裁到 f_b·V_HW 以下（選位算的最高檔是上限，速度低 ⇒ 經過線更短，仍可行）；
    圓柱封包順便記選位最高檔（空間特徵 v_sel）。"""
    if _RL4 is not None:                                              # 12/18 rl_4：抓取速度由分階段決策給
        return _RL4.grasp_packet(pa)
    if not SPEED_ON or not isinstance(pa, dict):
        return pa
    fl = pa.get('flow')
    if isinstance(fl, dict) and pa.get('kind', 'cyl') == 'cyl' and fl.get('v_cap') is not None:
        CTX['v_sel'] = float(fl['v_cap']) / V_HW
        CTX['f_lat'] = float(CTX.get('f_b', 1.0))                     # 12/17 新的一次夾取：經過速度比例重新起算（之後取接近中選過的最小值，speed_live）
    vmax = float(CTX.get('f_lat', CTX.get('f_b', 1.0))) * V_HW
    if isinstance(fl, dict):
        for k in ('v_cap', 'v_line'):
            if fl.get(k) is not None:
                fl[k + '_sel'] = float(fl[k])                         # 選位給的上限（之後每拍依目前 f_b 重算，speed_live）
                fl[k] = min(float(fl[k]), vmax)
    mo = pa.get('motm')
    if isinstance(mo, dict) and mo.get('v_g') is not None:
        mo['v_g'] = min(float(mo['v_g']), vmax)
    return pa


def speed_live(ctrl):
    """每拍（door_ahead_exec）：取物控制器的抓取點速度上限依目前 f_b 重算（12/17：原本只在封包到達時裁一次，用的是前一個決策的 f_b，
    RL 還不知道這個位置的選位最高檔 ⇒ 學不到在角落放慢）。控制器每拍讀 flow['v_cap']（door_pick_ctrl 接近／閉爪限速）。"""
    if not SPEED_ON:
        return
    fl = getattr(ctrl, 'flow', None)
    if isinstance(fl, dict) and fl.get('v_cap_sel') is not None:
        if getattr(ctrl, 'phase', None) in ('UNFOLD', 'APPROACH'):       # 12/17 鎖最慢：「這次要多快經過抓取點」是一次夾取的決定 ⇒ 接近中選過的最小 f_b
            CTX['f_lat'] = min(float(CTX.get('f_lat', 1.0)), float(CTX.get('f_b', 1.0)))   # （逐拍重算時 RL 要連續 10 次都選慢才夾得到角落，探索碰不到）
        vmax = float(CTX.get('f_lat', CTX.get('f_b', 1.0))) * V_HW
        fl['v_cap'] = min(float(fl['v_cap_sel']), vmax)
        if fl.get('v_line_sel') is not None:
            fl['v_line'] = min(float(fl['v_line_sel']), vmax)
