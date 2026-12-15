"""三維光達（Livox Mid-360，倒裝於車尾立柱頂端）視野與遮擋分析。12/15 Howard「繼續」（承 12/12 建議：Mid-360 倒裝車尾立柱 1.1–1.3 m）。

幾何（模擬模型，實車請再量）：底盤圓柱半徑 0.30 m、z 0.05–0.33；車尾收納盒 x −0.25～−0.07、y ±0.13、z 0.33–0.41；
手臂各連桿＝碰撞網格取樣點的凸包（verify_self_collision.link_clouds）；正向運動學 door_clear_door_fast.fk_all（底盤位姿取原點）。
感測器：Mid-360 垂直視角 −7°～+52°，倒裝 ⇒ 世界仰角 −52°～+7°、水平 360°。立柱視為半徑 0.02 m 的鉛直桿。
手臂姿勢：完整任務替身 t1async（開門→穿門→茶几→收納盒→抽屜→取筆→收納盒→回程）每 0.5 s 取一個。
輸出：每個立柱位置×高度的 地板可見半徑、各區域可見比例（中位數與最差 5%）、手臂離立柱最近距離（全程與各段）。
用法：python3 evaluation/lidar3d/coverage.py [--out 後續研究/三維光達/coverage.json]"""
import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
EV = os.path.dirname(HERE)
ROOT = os.path.dirname(EV)
sys.path[:0] = [EV, os.path.join(ROOT, 'src', 'ammr_wholebody_mpc')]

EL_LO, EL_HI = math.radians(-52.0), math.radians(7.0)               # 倒裝後的世界仰角範圍
BASE_R, BASE_Z0, BASE_Z1 = 0.30, 0.05, 0.33
BIN = (np.array([-0.25, -0.13, 0.33]), np.array([-0.07, 0.13, 0.41]))
MAST_R = 0.02
MASTS = {'正後方 (−0.28, 0)': (-0.28, 0.0), '左後方 (−0.20, +0.21)': (-0.20, 0.21)}
HEIGHTS = (1.1, 1.2, 1.3)


def hulls():
    """各手臂連桿（含夾爪）凸包的半空間式（連桿座標）與外接球。"""
    import door_clear_door_fast as CF
    DOC = CF.DOC
    out = {}
    for n in DOC.ARM_LINKS:
        P = np.asarray(DOC.CL[n], float)
        if len(P) < 8:
            continue
        try:
            H = ConvexHull(P)
        except Exception:                                             # noqa: BLE001
            continue
        c = P.mean(0)
        out[n] = dict(eq=H.equations, c=c, r=float(np.linalg.norm(P - c, axis=1).max()), P=P)
    return out


def fk(qf, names):
    import door_clear_door_fast as CF
    return CF.fk_all(np.asarray(qf, float), names)


def ray_hit_hull(S, D, tmax, eq, R, p):
    """射線 S＋t·D（t∈(1e-6, tmax)）是否穿過凸包（連桿座標半空間 eq：n·x＋b ≤ 0；連桿位姿 R, p）。S:(3,), D:(N,3), tmax:(N,)。"""
    s_ = R.T @ (S - p)
    d_ = D @ R                                                         # (N,3)：Rᵀ d
    n, b = eq[:, :3], eq[:, 3]
    num = -(n @ s_ + b)                                                # (M,)
    den = d_ @ n.T                                                     # (N,M)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = num[None, :] / den
    lo = np.where(den < 0, t, -np.inf).max(1)
    hi = np.where(den > 0, t, np.inf).min(1)
    par_bad = ((np.abs(den) < 1e-12) & (num[None, :] < 0)).any(1)     # 平行且在外側
    lo = np.maximum(lo, 1e-6)
    hi = np.minimum(hi, tmax)
    return (lo <= hi) & ~par_bad


def ray_hit_body(S, D, tmax):
    """底盤圓柱＋收納盒。"""
    hit = np.zeros(len(D), bool)
    a = D[:, 0] ** 2 + D[:, 1] ** 2                                    # 無限圓柱 x²＋y² ≤ R²，再限 z
    bq = 2 * (S[0] * D[:, 0] + S[1] * D[:, 1])
    cq = S[0] ** 2 + S[1] ** 2 - BASE_R ** 2
    disc = bq ** 2 - 4 * a * cq
    ok = (disc >= 0) & (a > 1e-12)
    sq = np.sqrt(np.where(ok, disc, 0.0))
    for t in ((-bq - sq) / np.where(a > 1e-12, 2 * a, 1.0), (-bq + sq) / np.where(a > 1e-12, 2 * a, 1.0)):
        z = S[2] + t * D[:, 2]
        hit |= ok & (t > 1e-6) & (t < tmax) & (z >= BASE_Z0) & (z <= BASE_Z1)
    with np.errstate(divide='ignore', invalid='ignore'):               # 頂面圓盤 z＝BASE_Z1
        t = (BASE_Z1 - S[2]) / D[:, 2]
    x, y = S[0] + t * D[:, 0], S[1] + t * D[:, 1]
    hit |= (t > 1e-6) & (t < tmax) & (x ** 2 + y ** 2 <= BASE_R ** 2)
    lo_b, hi_b = BIN                                                   # 盒子（軸對齊方塊，slab）
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (lo_b - S) / D, (hi_b - S) / D
    tn, tf = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
    hit |= (tn <= tf) & (tf > 1e-6) & (tn < tmax)
    return hit


def visible(S, P, H, T):
    """點 P(N,3) 從感測器 S 看得到：在視角內、不被底盤／盒子／手臂擋。"""
    V = P - S
    dist = np.linalg.norm(V, axis=1)
    D = V / dist[:, None]
    el = np.arcsin(np.clip(D[:, 2], -1, 1))
    inf = (el >= EL_LO) & (el <= EL_HI)
    tmax = dist - 1e-3
    blocked = ray_hit_body(S, D, tmax)
    for n, h in H.items():
        R, p = T[n][:3, :3], T[n][:3, 3]
        cw = R @ h['c'] + p                                            # 外接球先篩
        w = cw - S
        tc = D @ w
        dperp2 = (w @ w) - tc ** 2
        cand = inf & ~blocked & (dperp2 <= h['r'] ** 2) & (tc > -h['r']) & (tc - h['r'] < tmax)
        if cand.any():
            idx = np.where(cand)[0]
            blocked[idx] |= ray_hit_hull(S, D[idx], tmax[idx], h['eq'], R, p)
    return inf & ~blocked


def regions():
    """評估點（底盤座標）：方位每 4°。"""
    az = np.radians(np.arange(0, 360, 4))
    def ring(zs, rhos):
        return np.array([[r * math.cos(a), r * math.sin(a), z] for z in zs for r in rhos for a in az])
    R = dict(
        桌面帶=ring((0.45, 0.6, 0.75), np.arange(0.4, 2.01, 0.2)),
        行人軀幹帶=ring((0.9, 1.2, 1.5), np.arange(0.6, 3.01, 0.3)),
        低矮近處=ring((0.1, 0.2), np.arange(0.4, 1.01, 0.15)),
    )
    g = np.mgrid[-0.45:0.66:0.1, -0.55:0.56:0.1, 0.35:1.06:0.1].reshape(3, -1).T   # 手臂工作區：手臂座（x 0.11, z 0.33）附近 0.6 m 內、底盤上方
    g = g[(np.linalg.norm(g - np.array([0.11, 0.0, 0.40]), axis=1) <= 0.6) & ~((g[:, 0] >= -0.26) & (g[:, 0] <= -0.06) & (np.abs(g[:, 1]) <= 0.14) & (g[:, 2] <= 0.42))]
    R['手臂工作區'] = g
    return R


def floor_radius(S, H, T):
    """各方位（每 2°）地板最近可見點離底盤中心的距離（m）。"""
    out = []
    for a in np.radians(np.arange(0, 360, 2)):
        rr = np.arange(0.30, 4.01, 0.02)
        P = np.stack([S[0] + rr * math.cos(a), S[1] + rr * math.sin(a), np.zeros_like(rr)], 1)
        v = visible(S, P, H, T)
        if v.any():
            out.append(float(np.hypot(P[v][0, 0], P[v][0, 1])))
        else:
            out.append(float('inf'))
    return np.array(out)


def mast_clear(xy, h, Tl, H):
    """手臂各連桿取樣點到立柱（鉛直線段 z 0.33～h，半徑 MAST_R）的最近距離。"""
    best, who = 9.0, None
    for n, hh in H.items():
        R, p = Tl[n][:3, :3], Tl[n][:3, 3]
        W = hh['P'] @ R.T + p
        dz = np.clip(W[:, 2], BASE_Z1, h)
        d = np.sqrt((W[:, 0] - xy[0]) ** 2 + (W[:, 1] - xy[1]) ** 2 + (W[:, 2] - dz) ** 2) - MAST_R
        m = float(d.min())
        if m < best:
            best, who = m, n
    return best, who


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(ROOT, '後續研究', '三維光達', 'coverage.json'))
    ap.add_argument('--run', default='t1async')
    ap.add_argument('--dt', type=float, default=0.5)
    a = ap.parse_args()
    H = hulls()
    names = list(H)
    rows = np.load(os.path.join(EV, 'results', 'motm_direct', 'd2', a.run + '_stub.npz'))['rows']
    w = json.load(open(os.path.join(EV, 'results', 'motm_direct', 'd2', a.run + '_d2w.json')))
    ph = [(float(e['t']), str(e.get('phase'))) for e in w['events'] if e['what'] in ('pick_phase', 'pass_phase')]
    t_take = next(float(e['t']) for e in w['events'] if e['what'] == 'd2_takeover')
    def phase_at(t):
        cur = 'OPEN' if t >= t_take else 'NAV'
        for t_, p_ in ph:
            if t_ <= t:
                cur = p_
        return cur
    step = max(1, int(round(a.dt / 0.01)))
    sel = rows[::step]
    poses = [(float(r[0]), np.r_[0.0, 0.0, 0.0, r[4:10]], phase_at(float(r[0]))) for r in sel]
    key = {}
    for t_, nm in ((None, '收臂（穿門 DRIVE）'), ('OPEN', '開門中'), ('CLOSE', '茶几夾取'), ('BIN_DROP', '放入收納盒'), ('PULL', '拉抽屜')):
        cands = [p for p in poses if (p[2] == 'DRIVE' if t_ is None else p[2] == t_)]
        if cands:
            key[nm] = cands[len(cands) // 2]
    RG = regions()
    res = dict(run=a.run, n_poses=len(poses), el_range_deg=[-52, 7], masts={}, key_poses={k: dict(t=v[0], phase=v[2]) for k, v in key.items()})
    Tcache = [fk(qf, names) for _, qf, _ in poses]
    Tkey = {k: fk(v[1], names) for k, v in key.items()}
    for mname, xy in MASTS.items():
        for h in HEIGHTS:
            S = np.array([xy[0], xy[1], h])
            r = dict(floor={}, regions={}, regions_by_pose={}, mast=None)
            for k, T in Tkey.items():                                  # 關鍵姿勢：地板與各區域
                fr = floor_radius(S, H, T)
                fin = fr[np.isfinite(fr)]
                r['floor'][k] = dict(median_m=round(float(np.median(fin)), 2), p90_m=round(float(np.percentile(fin, 90)), 2), max_m=round(float(fin.max()), 2) if len(fin) else None, blocked_deg=int(2 * (~np.isfinite(fr)).sum()))
                r['regions_by_pose'][k] = {g: round(float(visible(S, P, H, T).mean()), 3) for g, P in RG.items()}
            vis = {g: [] for g in RG}
            for T in Tcache:                                           # 全程：各區域可見比例分布
                for g, P in RG.items():
                    vis[g].append(float(visible(S, P, H, T).mean()))
            r['regions'] = {g: dict(median=round(float(np.median(v)), 3), p05=round(float(np.percentile(v, 5)), 3), min=round(float(min(v)), 3)) for g, v in vis.items()}
            mc = [(mast_clear(xy, h, T, H), p[2], p[0]) for T, p in zip(Tcache, poses)]
            by = {}
            for (d, who), ph_, t_ in mc:
                if ph_ not in by or d < by[ph_][0]:
                    by[ph_] = (round(d, 3), who, round(t_, 1))
            worst = min(mc, key=lambda z: z[0][0])
            r['mast'] = dict(min_m=round(worst[0][0], 3), link=worst[0][1], phase=worst[1], t=round(worst[2], 1), by_phase=dict(sorted(by.items(), key=lambda kv: kv[1][0])[:8]))
            res['masts']['%s h=%.1f' % (mname, h)] = r
            print(mname, h, json.dumps(dict(floor=r['floor'], regions=r['regions'], mast=dict(min=r['mast']['min_m'], link=r['mast']['link'], phase=r['mast']['phase'])), ensure_ascii=False), flush=True)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(res, open(a.out, 'w'), ensure_ascii=False, indent=1)
    print('寫入', a.out)


if __name__ == '__main__':
    main()
