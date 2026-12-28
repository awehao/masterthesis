#!/usr/bin/env python3
"""夾著筆直接把抽屜推回去（DR_PUSH_CLOSE=1，預設關；2026-12-26 Howard：「車停著等手的約 27 秒…不符合移動中操作的理念」）。
原流程：筆抬起 → 收臂 → 放進車尾盒 → 展開 → 再抓把手 → 推回 → 放手 → 退開（Isaac 約 25 s，車都停在櫃前；第 672 趟就是這裡第二次抓把手沒抓到而失敗）。
這裡：筆抬起 → 手抬過面板、退到橫桿外側、放低 → 夾爪外殼下緣頂著橫桿推回（不抓把手、不需要理想連接）→ 車開走，放筆入盒與收臂都邊走邊做；推的時候底盤同時往出口方向移。
座標：p＝沿拉出方向離櫃心（m）、x＝橫向（拉出方向轉 +90°）、z＝離地。工具 z 朝下、工具 y（兩指開合方向）平行拉出方向 ⇒ 筆軸平行櫃寬，筆離橫桿 37 mm、不碰面板。
高度：推的時候 TCP z＝0.483 ⇒ 外殼下緣 0.510 頂在橫桿（中心 0.5125、半徑 0.013）；相機支架在 0.539 以上，高過橫桿頂 0.5255。
PushPath：控制器用的時間參考（手的世界位姿、底盤位姿、估計開度）。select_push：監督背景執行緒選底盤終點（逐點 IK 連續＋全身淨空＋關節速度）。"""
import math
import os

import numpy as np

import drawer_scene as D

SH = float(os.environ.get('DR_PUSH_SH', '0.0373'))                    # 夾爪外殼在橫桿高度處的半寬（由 link 凸包量得）
ZP = float(os.environ.get('DR_PUSH_Z', '0.483'))                      # 推的時候 TCP 高度
ZT = float(os.environ.get('DR_PUSH_ZT', '0.655'))                     # 越過面板（頂 0.600）時 TCP 高度；筆下緣約在 TCP 下 11 mm
GAP = float(os.environ.get('DR_PUSH_GAP', '0.03'))                    # 放低時外殼離橫桿的距離
LEAVE = float(os.environ.get('DR_PUSH_LEAVE', '0.004'))               # 推到離關閉限位這麼近就停（抽屜會自己滑進去；不硬頂限位）
T_OVER, T_PUSH = float(os.environ.get('DR_PUSH_T_OVER', '4.0')), float(os.environ.get('DR_PUSH_T', '2.8'))   # 名目時長（s）；關節太快就等比例拉長
QD = float(os.environ.get('DR_PUSH_QD', '0.85'))                      # 關節峰速上限（rad/s；硬體命令上限 1.0）
NOLIFT = os.environ.get('DR_PUSH_NOLIFT', '0') == '1'                  # 12/26 晚（預設關）：夾住筆後不先直抬（PICK_LIFT_M，任務設定 10 cm）、不停下確認，直接走「抬過面板」那段（省約 1.5 s；途中照樣每拍檢查筆有沒有掉）
LIFT_M = float(os.environ.get('PICK_LIFT_M', '0.05'))
ENV_MIN, BASE_MIN, SELF_MIN, LIM_MIN = 0.010, 0.06, 0.0058, 0.08      # 選位門檻（執行門檻 env／self 5 mm、底盤 20 mm）
LAGS = tuple(float(x) for x in os.environ.get('DR_PUSH_LAGS', '').split(',') if x)   # 12/28（空＝關，原行為）：選推法時，車子照計畫晚這麼多秒也要過（快速模擬 f6_NM_B9u、Isaac 933／935：車慢約半秒 ⇒ 手臂自身間距掉到 1–4 mm 而中止）；都沒過的才照原來的挑法
KB = float(os.environ.get('DR_PUSH_KB', '0.55'))                      # 照原來的走法都經不起車子慢一點 ⇒ 改成底盤在前 55 % 就走到位（夾筆時站得近、手臂縮著，抬過面板時要先退開；只有 LAGS 開著才會用到）
V_EXIT = 0.2                                                          # 評分用：底盤多靠近出口 1 m 省多少時間（s）＝1/V_EXIT


def mj(u):
    u = min(max(float(u), 0.0), 1.0)
    return u ** 3 * (10.0 + u * (-15.0 + 6.0 * u))


def _rotvec(w):
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = np.asarray(w, float) / th; Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def _log(Rm):
    c = max(-1.0, min(1.0, (float(np.trace(Rm)) - 1.0) / 2.0)); th = math.acos(c)
    v = np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]])
    if th < 1e-9:
        return v / 2.0
    if math.pi - th < 1e-6:                                           # 翻面選最小轉角 ⇒ 正常不會到 180°
        return np.array([0.0, 0.0, math.pi])
    return v * th / (2.0 * math.sin(th))


def bar_p():
    """關閉時橫桿外緣離櫃心（沿拉出方向，m）。"""
    b = D.SPEC['drawer']['handle']['bar']
    return -float(b['center'][1]) + float(b['radius'])


def frame():
    o = np.array([float(D.POSE[0]), float(D.POSE[1])]); pu = np.asarray(D.PULL[:2], float); return o, pu, np.array([-pu[1], pu[0]])


def push_R(flip):
    """工具 z 朝下、工具 y 平行拉出方向（筆軸平行櫃寬）。"""
    _, pu, n = frame()
    return D.marker_T(np.zeros(3), math.atan2(n[1], n[0]), flip)[:3, :3]


def best_flip(R0):
    a = [float(np.linalg.norm(_log(np.asarray(R0, float).T @ push_R(f)))) for f in (False, True)]
    return bool(a[1] < a[0])


class PushPath:
    """T0＝筆抬起後手的世界位姿、b0＝當時底盤（x, y, 偏航）、plan＝select_push 的結果（或同欄位的 dict）。時間 t 從 0 起算：0…To 越過面板並放低，To…To+Tp 推。"""

    def __init__(self, T0, b0, plan):
        o, pu, n = frame(); T0 = np.asarray(T0, float); d = T0[:2, 3] - o
        self.o, self.pu, self.n = o, pu, n
        self.p0, self.x0, self.z0 = float(d @ pu), float(d @ n), float(T0[2, 3])
        self.R0 = T0[:3, :3].copy(); self.wr = _log(self.R0.T @ push_R(bool(plan['flip'])))
        self.q_open0 = float(plan['q_open']); self.bar = bar_p()
        self.p1, self.p2 = self.bar + self.q_open0 + SH + GAP, self.bar + LEAVE + SH
        self.x1 = float(plan.get('x1', 0.0))
        self.b0 = np.asarray(b0, float)[:3].copy(); b2 = np.asarray(plan['b2'], float)[:3]
        self.db = np.r_[b2[:2] - self.b0[:2], (b2[2] - self.b0[2] + math.pi) % (2 * math.pi) - math.pi]
        self.To, self.Tp = float(plan['To']), float(plan['Tp'])
        self.kb = float(plan.get('kb', 1.0))                          # 底盤在整段的前多少比例就走完（1＝原行為：平均分配在整段）

    def tcp(self, t):
        r = t / self.To; m = mj((r - 0.2) / 0.6)
        z = self.z0 + (max(ZT, self.z0) - self.z0) * mj(r / 0.45) + (ZP - max(ZT, self.z0)) * mj((r - 0.55) / 0.45)
        p = self.p0 + (self.p1 - self.p0) * m + (self.p2 - self.p1) * mj((t - self.To) / self.Tp)
        x = self.x0 + (self.x1 - self.x0) * m
        T = np.eye(4); T[:3, :3] = self.R0 @ _rotvec(m * self.wr); T[:2, 3] = self.o + p * self.pu + x * self.n; T[2, 3] = z
        return T

    def base(self, t):
        return self.b0 + mj(t / (self.kb * (self.To + self.Tp))) * self.db

    def pxz(self, T):
        d = np.asarray(T, float)[:2, 3] - self.o
        return float(d @ self.pu), float(d @ self.n), float(T[2][3] if not isinstance(T, np.ndarray) else T[2, 3])

    def open_est(self, p_tcp):
        """外殼頂到哪、抽屜就在哪（單向：只會更關）。"""
        return min(self.q_open0, max(0.0, float(p_tcp) - SH - self.bar))


def select_push(T_lift, b0, q0, q_open, exit_xy=None, n=18):
    """T_lift：筆抬起後的手位姿（世界，名目）；b0：底盤；q0：該位姿的手臂關節解；exit_xy：關好後要去的方向上的點。回傳 plan dict 或 None。"""
    import cyl_reach_map as M
    import door_clear_door_fast as CF
    import door_fast_kin as DFK
    o, pu, nn = frame(); T_lift = np.asarray(T_lift, float).copy(); b0 = np.asarray(b0, float)[:3]
    if NOLIFT:
        T_lift[2, 3] -= LIFT_M                                        # 監督給的是直抬之後的位姿；不先抬 ⇒ 從夾住的高度開始
    g0 = None
    for sd in ([] if q0 is None else [np.asarray(q0, float)]):        # q0＝起始猜測（俯視看筆時的手臂關節）⇒ 解出來就在手臂真正會在的那個姿勢分支上
        q_, r_, s_ = DFK.ik_closure_fc(T_lift, b0, sd); q_ = sd + ((np.asarray(q_, float) - sd + math.pi) % (2 * math.pi) - math.pi)
        g0 = q_ if r_ <= 1e-4 and s_ >= 0.02 else None
    if g0 is None:                                                    # 沒給或不收斂 ⇒ 多個起始猜測各解一次（只用 M.ik 的 4 個會偶發全部不收斂，pp1_B2r）
        import drawer_reach as R
        g0 = (R.ik_branch(T_lift, b0, 0.05) or M.ik(T_lift, b0) or (None,))[0]
    if g0 is None:
        select_push.why = dict(ik_lift=1)
        return None
    q0 = np.asarray(g0, float)
    fl = best_flip(T_lift[:3, :3]); lo, hi = np.asarray(M.LIM.lower, float), np.asarray(M.LIM.upper, float); best, why = None, {}
    ex = None if exit_xy is None else np.asarray(exit_xy, float)[:2]
    sg = 0.0 if ex is None else float(np.sign((ex - b0[:2]) @ nn))   # 出口在櫃子的哪一側
    ye = 0.0 if ex is None else (math.atan2(*(ex - b0[:2])[::-1]) - b0[2] + math.pi) % (2 * math.pi) - math.pi
    for kb in ((1.0, KB) if LAGS else (1.0,)):
        if best is not None and best['robust']:
            break
        for back in (0.0, 0.05):
            for la in (0.2, 0.1, 0.0):
                for dy in ((0.35, 0.0) if abs(ye) > 0.35 else (0.0,)):
                    if la == 0.0 and dy > 0.0 and back > 0.0:
                        continue
                    b2 = np.r_[b0[:2] + back * pu + la * sg * nn, b0[2] + dy * float(np.sign(ye))]
                    plan = dict(flip=fl, q_open=float(q_open), b2=[float(x) for x in b2], To=T_OVER, Tp=T_PUSH, x1=0.0, **({} if kb == 1.0 else dict(kb=kb)))
                    P = PushPath(T_lift, b0, plan); T = P.To + P.Tp

                    def walk(lag):                                        # 整段走一遍（底盤晚 lag 秒）：回傳（哪裡不合格, 各項最小值, 關節峰速）
                        prev = q0.copy(); mn = dict(env=9.0, base=9.0, self=9.0, lim=9.0); qd = 0.0; bad = None; tp = 0.0
                        for t in np.linspace(0.0, T, (n if lag == 0.0 else 2 * n) + 1):   # 晚到的那幾遍取密一倍：窄的地方只有零點幾秒
                            q, r, sm = DFK.ik_closure_fc(P.tcp(t), P.base(t - lag), prev); q = np.asarray(q, float); q = prev + ((q - prev + math.pi) % (2 * math.pi) - math.pi)
                            if r > 1e-4 or sm < 0.02:
                                bad = 'ik'; break
                            if t > 0.0:
                                qd = max(qd, float(np.abs(q - prev).max()) / (t - tp))
                            D.set_open(P.open_est(P.pxz(P.tcp(t))[0]) if t > P.To else P.q_open0)
                            c = CF.clear_door_fast(np.r_[P.base(t - lag), q, math.radians(85.0)], M._T_WH0)
                            mn = dict(env=min(mn['env'], float(c['env'])), base=min(mn['base'], float(c['base'])), self=min(mn['self'], float(c['self'])), lim=min(mn['lim'], float(min((q - lo).min(), (hi - q).min()))))
                            if NOLIFT and P.tcp(t)[2, 3] < T_lift[2, 3] + 0.03 and float(c['env']) >= 0.0065:   # 剛離開夾住的高度：手指離抽屜底板本來就只有約 9 mm（執行門檻 5 mm），不拿選位門檻擋
                                mn['env'] = max(mn['env'], ENV_MIN)
                            if mn['env'] < ENV_MIN or mn['base'] < BASE_MIN or mn['self'] < SELF_MIN or mn['lim'] < LIM_MIN:
                                bad = min((mn['env'] - ENV_MIN, 'env'), (mn['base'] - BASE_MIN, 'base'), (mn['self'] - SELF_MIN, 'self'), (mn['lim'] - LIM_MIN, 'lim'))[1]; break
                            prev, tp = q, t
                        return bad, mn, qd
                    bad, mn, qd = walk(0.0)
                    if bad is not None:
                        why[bad] = why.get(bad, 0) + 1; continue
                    k = max(1.0, 1.08 * qd / QD)                          # 取樣較粗，峰速多抓 8 %
                    J = k * T + (0.0 if ex is None else float(np.hypot(*(b2[:2] - ex))) / V_EXIT)
                    if LAGS and (best is None or not best['robust'] or J < best['J']):
                        robust = all(walk(g_)[0] is None for g_ in LAGS)
                    else:
                        robust = not LAGS
                    if best is None or (robust, kb == 1.0, -J) > (best['robust'], best.get('kb', 1.0) == 1.0, -best['J']):
                        best = dict(plan, robust=robust, To=round(k * P.To, 3), Tp=round(k * P.Tp, 3), J=J, qd=round(qd / k, 3), env=round(mn['env'], 4), self=round(mn['self'], 4), base=round(mn['base'], 4), lim=round(mn['lim'], 3), back=back, side=la * sg, dyaw=round(b2[2] - b0[2], 3))
    D.set_open(float(q_open))
    if best is None:
        select_push.why = why
        return None
    best.pop('J')
    return best


select_push.why = {}
