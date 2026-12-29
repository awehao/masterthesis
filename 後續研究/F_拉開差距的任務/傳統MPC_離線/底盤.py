#!/usr/bin/env python3
"""GMPC（SE(2) 誤差）對傳統 MPC（x, y, θ 三個數分開算誤差）：只換誤差的算法，其他全部相同。
在參考座標裡寫，兩者的線性化模型一樣（−ad(ξ_ref)），差別只在 e0：
  GMPC    e = log(X_ref⁻¹ X) = (V(θ)⁻¹ R_refᵀ Δp, θ)
  傳統    e = (R_refᵀ Δp, wrap(Δθ))                       （沿參考線性化；Kühne 2004、Klančar 2007 這類）
  傳統-現 e 同傳統，但命令照「現在的車頭」解讀（沿目前狀態線性化，B＝R(θ_now)）⇒ 比較強的寫法，一併列出。
理想車體（命令立即生效）、同樣的速度框、加速度框、輪速限制、權重、步數 20、50 ms。
12/30 看結果前定的指標：走完 12 s 內，位置誤差回到 3 cm 且車頭 3° 以內並留在裡面的時間；過程中位置誤差的最大值與累積（∫|Δp| dt）。"""
import json, sys, math
import numpy as np
sys.path[:0] = ['/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import ammr_wholebody_mpc.gmpc as G
from ammr_wholebody_mpc.se2 import from_xytheta, to_xytheta, exp_, geodesic_error as geo
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
QYAW = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
N, DT = 20, 0.05
CFG = G.GMPCConfig(N=N, dt=DT, u_min=np.array([-0.26, -0.26, -0.8]), u_max=np.array([0.26, 0.26, 0.8]), a_max=np.array([0.5, 0.5, 2.0]),
                   Q=np.diag([10., 10., QYAW]), R=np.diag([.5, .5, .2]), Qf=5 * np.diag([10., 10., QYAW]), wheel_coupling=True)


def e_trad(Xr, X):
    r, x = to_xytheta(Xr), to_xytheta(X)
    d = Xr[:2, :2].T @ (x[:2] - r[:2])
    return np.array([d[0], d[1], wrap(x[2] - r[2])])


def e_now(Xr, X):                                             # B＝R(θ_now)：把平移誤差轉到車子現在的座標
    r, x = to_xytheta(Xr), to_xytheta(X)                      # 參考速度也轉（見 run）
    d = X[:2, :2].T @ (x[:2] - r[:2])
    return np.array([d[0], d[1], wrap(x[2] - r[2])])


METH = {'GMPC': geo, '傳統': e_trad, '傳統-現': e_now}


def run(meth, dth, dp, v, w, T=12.0):
    G.geodesic_error = METH[meth]
    s = G.GMPC(CFG)
    xi = np.array([v[0], v[1], w])
    n = int(T / DT)
    Xr = [from_xytheta(0, 0, 0)]
    for _ in range(n + N + 1):
        Xr.append(Xr[-1] @ exp_(xi * DT))
    X = from_xytheta(dp[0], dp[1], dth); up = np.zeros(3)
    E, bad = [], 0
    for k in range(n):
        a, b = to_xytheta(Xr[k]), to_xytheta(X)
        E.append((math.hypot(b[0] - a[0], b[1] - a[1]), abs(wrap(b[2] - a[2]))))
        xr = xi.copy()
        if meth == '傳統-現':                                     # 參考速度也轉到現在的車頭方向
            xr[:2] = X[:2, :2].T @ Xr[k][:2, :2] @ xi[:2]
        r = s.solve(X, Xr[k:k + N + 1], np.tile(xr, (N, 1)), up)
        u = np.asarray(r.u_opt, float)
        if not np.all(np.isfinite(u)): bad += 1; u = np.zeros(3)
        X = X @ exp_(u * DT); up = u
    E = np.array(E); ins = (E[:, 0] < 0.03) & (E[:, 1] < math.radians(3))
    out = np.where(~ins)[0]; ts = 0.0 if len(out) == 0 else (None if out[-1] == n - 1 else (out[-1] + 1) * DT)
    return dict(m=meth, dth=round(math.degrees(dth)), dp=list(dp), v=list(v), w=w, ts=ts, emax=float(E[:, 0].max()), eint=float(E[:, 0].sum() * DT), bad=bad)


if __name__ == '__main__':
    R = []
    for nm, v, w in (('直走', (0.20, 0.0), 0.0), ('邊走邊轉', (0.20, 0.0), 0.4), ('斜走', (0.14, 0.14), 0.0), ('停著對位', (0.0, 0.0), 0.0)):
        for dp in ((0.0, 0.0), (-0.2, 0.1)):
            for d in (0, 30, 60, 90, 120, 150, 175):
                for m in METH:
                    r = run(m, math.radians(d), dp, v, w); r['case'] = nm; R.append(r)
    json.dump(R, open(sys.argv[1], 'w'), ensure_ascii=False)
    for nm in ('直走', '邊走邊轉', '斜走', '停著對位'):
        for dp in ([0.0, 0.0], [-0.2, 0.1]):
            print('\n', nm, '起點位置差', dp, '｜回到 3 cm/3° 的秒數（最大位置誤差 cm）')
            for d in (0, 30, 60, 90, 120, 150, 175):
                print('%4d° ' % d, '  '.join('%s %5s (%4.1f)' % (m, '—' if (q := [r for r in R if r['case'] == nm and r['dp'] == dp and r['dth'] == d and r['m'] == m][0])['ts'] is None else '%.2f' % q['ts'], q['emax'] * 100) for m in METH))
