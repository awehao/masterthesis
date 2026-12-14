"""後續研究 A：手臂動態避障（住宅任務）。

把導航追蹤器給的動態障礙物（行人等，2D：位置、速度、半徑）轉成「時域掃掠柱體」三維箱，
交給住宅任務全身求解核心（evaluation/gmpc_wb_ramp.py）的外掛下界列（extra_rows，本包新增、預設不啟用），
讓夾爪與手臂連桿到障礙物的距離進同一個全身 QP，由最佳化自己分配底盤與手臂誰讓路。

做法（封存導航 src/.../gmpc_wb.py 不動）：
  ARM_AVOID=1 時，在控制工作程序匯入本模組 ⇒ 包一層 GMPC.solve：手臂作用模式、且呼叫端沒給 body_obst 時，
  由同一份 obstacles 產生 body_obst 再交原 solve。ARM_AVOID 未設＝不匯入、不包裝，行為與原本逐位元相同。

柱體箱：中心 (x, y) 起、沿等速 v 掃掠 T_SWEEP 秒的軸對齊外包盒，xy 各邊加半徑，高 0–H_COL。
  只用非靜態障礙；中心落在已知家具外框（外擴 FURN_SKIP）內的視為家具誤判（桌腳），不加。
  2D 追蹤器沒有高度 ⇒ 柱高取保守值；三維光達接上後改用量到的高度（後續 A4）。
"""
import json
import math
import os
import time

import numpy as np

ON = os.environ.get('ARM_AVOID', '0') == '1'
D_BODY = float(os.environ.get('ARM_AVOID_D', '0.10'))          # 手臂到柱體的目標淨空 m
T_SWEEP = float(os.environ.get('ARM_AVOID_T', '1.0'))          # 掃掠秒數（＝預測時域 N·dt）
H_COL = float(os.environ.get('ARM_AVOID_H', '1.8'))            # 柱高 m
LINKS = tuple(x for x in os.environ.get('ARM_AVOID_LINKS', 'link3,link4,link5').split(',') if x)
FURN_SKIP = float(os.environ.get('ARM_AVOID_FURN_SKIP', '0.15'))
SLOPE, D_ACT, STRIDE = 0.5, 0.60, 2
MODE = os.environ.get('ARM_AVOID_MODE', 'cyl')                 # cyl＝逐步預測圓柱列（外掛列）；box＝時域掃掠箱（既有 body_obst，單拍核對會無解，僅留對照）
GAMMA = float(os.environ.get('ARM_AVOID_GAMMA', '0.1'))        # 離散時間 CBF 衰減率（每步）：h_k ≥ (1−γ)^(k+1)·h_now，h＝淨空−D
PRUNE = float(os.environ.get('ARM_AVOID_PRUNE', '0.15'))       # 名目淨空比下界大超過此值的列不加
R_ACT = float(os.environ.get('ARM_AVOID_R_ACT', '1.6'))        # 障礙中心離底盤超過此距離不考慮
LOG = os.environ.get('ARM_AVOID_LOG')

_GRIP, _LAABB, _FURN = None, {}, None
STATS = dict(calls=0, with_boxes=0, active=0, fallback=0)
_log_f = None


def _grip_corners(K):
    """夾爪（link6、link_eef、夾爪本體、開爪手指）點雲在 TCP 座標的軸對齊包圍盒 8 角（同 bottle_s1_ctrl._obb_tcp）。"""
    global _GRIP
    if _GRIP is None:
        import bottle_s1_geom as G
        q0 = np.r_[0.0, 0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0, 0.0]
        Ti = np.linalg.inv(K.fk(q0, 'link_tcp'))
        W = G.link_world(q0, G.Q_OPEN)
        P = np.vstack([v for k, v in W.items() if k in ('link6', 'link_eef', 'uflite_gripper_link', 'uflite_finger1', 'uflite_finger2')])
        Pt = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
        lo, hi = Pt.min(axis=0), Pt.max(axis=0)
        _GRIP = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return _GRIP


def _link_aabb(name):
    if name not in _LAABB:
        import bottle_s1_geom as G
        P = G.C.CL[name]
        lo, hi = P.min(axis=0), P.max(axis=0)
        _LAABB[name] = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return _LAABB[name]


def _furniture():
    """場景家具外框（xy 軸對齊外包，世界座標）；用來排除被追蹤器當成動態的桌腳等。"""
    global _FURN
    if _FURN is None:
        _FURN = []
        try:
            import door_pass_ctrl as P
            sh, _ = P.W._static()
            for name, c, R, hs in sh:
                nm = str(name)
                if not nm.startswith('scene:') or any(k_ in nm for k_ in ('wall', 'partition', 'door')):
                    continue
                c, R, hs = np.asarray(c, float), np.asarray(R, float), np.asarray(hs, float)
                ext = np.abs(R[:2, :]) @ hs                         # 旋轉箱的 xy 外包半寬
                _FURN.append((c[:2] - ext[:2], c[:2] + ext[:2]))
        except Exception as e_:                                    # 場景模型不可用 ⇒ 不排除（記錄）
            _FURN = []
            _write(dict(what='furniture_unavailable', err=str(e_)[:200]))
    return _FURN


def _in_furniture(x, y):
    for lo, hi in _furniture():
        if lo[0] - FURN_SKIP <= x <= hi[0] + FURN_SKIP and lo[1] - FURN_SKIP <= y <= hi[1] + FURN_SKIP:
            return True
    return False


def sweep_boxes(obstacles, T=T_SWEEP, H=H_COL):
    """動態障礙 → [(中心(3), 尺寸(3))]：起點到 T 秒後等速位置的外包盒。"""
    out = []
    for o in obstacles or []:
        if o.get('static'):
            continue
        x, y, r = float(o['x']), float(o['y']), float(o.get('radius', 0.0))
        if _in_furniture(x, y):
            continue
        vx, vy = float(o.get('vx', 0.0)), float(o.get('vy', 0.0))
        x1, y1 = x + vx * T, y + vy * T
        out.append((np.array([(x + x1) / 2, (y + y1) / 2, H / 2]), np.array([abs(x1 - x) + 2 * r, abs(y1 - y) + 2 * r, H])))
    return out


def body_obst(obstacles, K):
    boxes = sweep_boxes(obstacles)
    if not boxes:
        return None
    bodies = [dict(link='link_tcp', name='grip', pts=_grip_corners(K))]
    bodies += [dict(link=n_, name=n_, pts=_link_aabb(n_)) for n_ in LINKS]
    return dict(boxes=boxes, bodies=bodies, d_safe=D_BODY * math.sqrt(1.0 + SLOPE ** 2), d_act=D_ACT, slope=SLOPE, stride=STRIDE)


def dyn_obstacles(obstacles):
    out = []
    for o in obstacles or []:
        if o.get('static'):
            continue
        x, y = float(o['x']), float(o['y'])
        if _in_furniture(x, y):
            continue
        out.append((np.array([x, y]), np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))]), float(o.get('radius', 0.0))))
    return out


def _bodies(K):
    return [('link_tcp', 'grip', _grip_corners(K))] + [(n_, n_, _link_aabb(n_)) for n_ in LINKS]


class _Cyl:
    """直立圓柱（行人等動態障礙）：水平距離；中心等速預測。"""
    def __init__(self, c, v, r):
        self.c, self.v, self.r = np.asarray(c, float), np.asarray(v, float), float(r)

    def mg(self, p, t):
        d = p[:2] - (self.c + self.v * t)
        dist = float(np.linalg.norm(d))
        if dist < 1e-6:
            return None
        return dist - self.r, np.r_[d / dist, 0.0]


class _Box:
    """靜態有向箱（桌上雜物、層板等手臂高度障礙）：三維有號距離與梯度（世界座標）。"""
    def __init__(self, c, half, R=None):
        self.c, self.h = np.asarray(c, float), np.asarray(half, float)
        self.R = np.eye(3) if R is None else np.asarray(R, float)

    def mg(self, p, t):
        pl = self.R.T @ (p - self.c)
        dd = np.abs(pl) - self.h
        out = np.maximum(dd, 0.0)
        no = float(np.linalg.norm(out))
        if no > 1e-9:
            g = np.sign(pl) * out / no
            return no, self.R @ g
        a = int(np.argmax(dd))                                  # 在箱內：最淺的面
        g = np.zeros(3); g[a] = 1.0 if pl[a] >= 0 else -1.0
        return float(dd[a]), self.R @ g


def static_boxes():
    """ARM_AVOID_BOXES＝json 檔：[{"c":[x,y,z],"s":[sx,sy,sz],"yaw":deg}, ...]（模擬中用真值；三維光達接上後由量測產生）。"""
    path = os.environ.get('ARM_AVOID_BOXES')
    if not path:
        return []
    out = []
    for b in json.load(open(path)):
        y = math.radians(float(b.get('yaw', 0.0)))
        R = np.array([[math.cos(y), -math.sin(y), 0.0], [math.sin(y), math.cos(y), 0.0], [0.0, 0.0, 1.0]])
        out.append(_Box(b['c'], np.asarray(b['s'], float) / 2.0, R))
    return out


_STATIC = None


def extra_rows(obstacles, X_now, q_arm, K, boxes=None):
    """逐步預測障礙列：第 k 步（狀態在 (k+1)·dt）手臂各本體到障礙的淨空 ≥ d_k。
    動態障礙＝直立圓柱（水平距離、等速預測中心）；靜態障礙＝有向箱（三維有號距離）。
    離散時間 CBF：h_k ≥ (1−γ)^(k+1)·h_now，h＝淨空−D_BODY；h_now≥0 時允許以有界速率接近邊界，h_now<0 時要求指數恢復（不要求瞬間跳出）。
    每個本體、每步、每個障礙只取名目最近的角點一列。回傳 (函式, 目前最小淨空)；附近沒有障礙回 (None, None)。"""
    global _STATIC
    if boxes is None:
        if _STATIC is None:
            _STATIC = static_boxes()
        boxes = _STATIC
    p0 = np.asarray(X_now[:2, 2], float)
    obs = [_Cyl(c, v, r) for c, v, r in dyn_obstacles(obstacles) if float(np.linalg.norm(c - p0)) - r < R_ACT]
    obs += [b for b in boxes if float(np.linalg.norm(b.c[:2] - p0)) - float(np.linalg.norm(b.h[:2])) < R_ACT]
    if not obs:
        return None, None
    import gmpc_wb_ramp as GW                                   # 住宅任務全身求解核心（gmpc_wb.py 的版本化複本；封存原檔不動）
    th = math.atan2(X_now[1, 0], X_now[0, 0])
    q_now = np.r_[p0, th, np.asarray(q_arm, float)]
    bodies = _bodies(K)
    m_body = {}
    for link, name, pts in bodies:
        T, J = GW.FastChain.of(K, link).fk_jac(q_now)
        P = [GW.point_jac(T, J, off)[0] for off in pts]
        for j_o, o in enumerate(obs):
            ms = [mg[0] for mg in (o.mg(p, 0.0) for p in P) if mg is not None]
            m_body[(name, j_o)] = min(ms) if ms else D_ACT
    m_min = min(m_body.values())
    if m_min > D_ACT + 0.5:                                     # 全部很遠：不加列
        return None, None

    def build(ctx):
        N, n, nz, n_arm, Nm = ctx['N'], ctx['n'], ctx['nz'], ctx['n_arm'], ctx['Nm']
        U0, Mq, cq, Gam, Xr, en = ctx['U0'], ctx['Mq'], ctx['cq'], ctx['Gamma'], ctx['X_ref_win'], ctx['e_nom']
        dt = float(ctx['dt'])
        rows, ls, tags = [], [], []
        for k in range(0, N, STRIDE):
            tk = (k + 1) * dt
            qf = np.r_[ctx['pose_from_err'](Xr[k + 1], en[k]), Mq[k] @ U0 + cq[k]]
            BG = ctx['pose_jac'](Xr[k + 1], en[k]) @ Gam[k * n:(k + 1) * n, :]
            Mk = Mq[k]
            for link, name, pts in bodies:
                T, J = ctx['FastChain'].of(ctx['K'], link).fk_jac(qf)
                PJ = [ctx['point_jac'](T, J, off) for off in pts]
                for j_o, o in enumerate(obs):
                    dk = D_BODY + (1.0 - GAMMA) ** (k + 1) * (m_body[(name, j_o)] - D_BODY)   # 目前淨空取該本體最近角點（每步選的角點可不同；保守）
                    best = None
                    for pw, Jp in PJ:
                        mg = o.mg(pw, tk)
                        if mg is None:
                            continue
                        if best is None or dk - mg[0] > best[0]:
                            best = (dk - mg[0], mg[1], Jp, mg[0])
                    if best is None or best[0] < -PRUNE:
                        continue
                    _, nv, Jp, mnom = best
                    row = np.zeros(nz + n_arm)
                    row[:Nm] = nv @ Jp[:, :3] @ BG
                    row[nz:] = nv @ Jp[:, 3:] @ Mk
                    rows.append(row); ls.append(dk - mnom + float(row[nz:] @ U0)); tags.append(name)
        if not rows:
            return None, [], []
        return np.array(rows), np.array(ls), tags
    return build, m_min



def _write(rec):
    global _log_f
    if not LOG:
        return
    if _log_f is None:
        os.makedirs(os.path.dirname(os.path.abspath(LOG)), exist_ok=True)
        _log_f = open(LOG, 'a', buffering=1)
    _log_f.write(json.dumps(rec, ensure_ascii=False) + '\n')


def install():
    """包裝 GMPC.solve（只在 ARM_AVOID=1 時由控制工作程序呼叫）。"""
    import gmpc_wb_ramp as GW                                   # 住宅任務全身求解核心（gmpc_wb.py 的版本化複本；封存原檔不動）
    if getattr(GW.GMPC.solve, '_arm_avoid', False):
        return
    orig = GW.GMPC.solve

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, **kw):
        if arm is None or arm.get('mode') != 'active' or arm.get('_inner') or arm.get('body_obst') is not None:
            return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
        STATS['calls'] += 1
        if STATS['calls'] % 200 == 1:                              # 定期記呼叫數：區分「有掛上但附近沒障礙」與「沒掛上」
            _write(dict(what='stats', t=round(time.time(), 1), **STATS))
        t0 = time.perf_counter()
        p = X_now[:2, 2]
        if MODE == 'box':
            bo = body_obst(obstacles, arm['K'])
            if bo is None:
                return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
            STATS['with_boxes'] += 1
            r = orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, dict(arm, body_obst=bo), **kw)
            ck = r.arm_check or {}
            rec = dict(rows=ck.get('ob_rows'), bind=ck.get('ob_bind'), boxes=[[round(float(v), 3) for v in list(c[:2]) + list(s[:2])] for c, s in bo['boxes']])
        else:
            fn, m_min = extra_rows(obstacles, X_now, arm['q_arm'], arm['K'])
            if fn is None:
                return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
            STATS['with_boxes'] += 1
            r = orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, dict(arm, extra_rows=fn), **kw)
            ck = r.arm_check or {}
            ex = ck.get('ex') or {}
            rec = dict(rows=ex.get('rows', 0), bind=ex.get('bind'), m_now=round(float(m_min), 4))
        fb = ck.get('fallback')
        STATS['fallback'] += int(fb is not None)
        STATS['active'] += int(int(rec.get('rows') or 0) > 0)
        _write(dict(t=round(time.time(), 3), ms=round((time.perf_counter() - t0) * 1e3, 2), base=[round(float(p[0]), 3), round(float(p[1]), 3)],
                    status=str(r.status), fallback=fb, **rec))
        return r

    solve._arm_avoid = True
    GW.GMPC.solve = solve
    _write(dict(what='install', mode=MODE, gamma=GAMMA, prune=PRUNE, d_body=D_BODY, t_sweep=T_SWEEP, h_col=H_COL, links=list(LINKS), furn_skip=FURN_SKIP))
