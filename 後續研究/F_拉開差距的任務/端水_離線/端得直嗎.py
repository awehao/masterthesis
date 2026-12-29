#!/usr/bin/env python3
"""夾到圓柱（當成一杯水）之後，手臂能不能全程把杯子端直：從真的夾到那一刻的關節角出發，要求杯子一直直立，走到底盤附近的各個位置，看走不走得到、離關節限位多遠、會不會碰到自己。
杯子直立＝夾取當下杯軸是鉛直的，之後夾爪只能繞鉛直軸轉。用法：端得直嗎.py <趟號…>"""
import json, sys, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P, gmpc_wb_ramp as GR
K = P.K; F = GR.FastChain.of(K, 'link_tcp'); lo, hi = np.array([-6.2, -2.60, -0.061, -6.2, -2.16, -6.2]), np.array([6.2, 2.60, 5.2, 6.2, 2.16, 6.2])


def go(q, p, R0, n=40, free=True):
    """從 q 走直線到底盤座標位置 p、杯子維持直立（繞鉛直軸自由），回傳關節角與最差位置差。"""
    q = q.copy(); T, _ = F.fk_jac(np.r_[0, 0, 0, q]); a = T[:3, 3].copy(); path = [q.copy()]
    for k in range(1, n + 1):
        pt = a + (p - a) * k / n
        for _ in range(8):
            T, J = F.fk_jac(np.r_[0, 0, 0, q]); Ja = J[:, 3:]; up = T[:3, :3] @ R0; e_up = np.cross(up, [0, 0, 1.0])      # 杯軸要轉回鉛直的轉動量
            e = np.r_[pt - T[:3, 3], e_up[:2]]; Jr = np.vstack([Ja[:3], Ja[3:5]]); d = Jr.T @ np.linalg.solve(Jr @ Jr.T + 1e-5 * np.eye(5), e)
            g = np.zeros(6); m = (hi + lo) / 2; g[[1, 2, 4]] = 0.02 * (np.array([0, 1.5, 0]) - q[[1, 2, 4]]); N = np.eye(6) - np.linalg.pinv(Jr) @ Jr; q = np.clip(q + np.clip(d + N @ g, -.15, .15), lo, hi)
            if np.linalg.norm(e) < 1e-4: break
        path.append(q.copy())
    T, _ = F.fk_jac(np.r_[0, 0, 0, q]); up = T[:3, :3] @ R0; return np.array(path), np.linalg.norm(T[:3, 3] - p), np.degrees(np.arccos(np.clip(up[2], -1, 1)))


for r in sys.argv[1:]:
    d = M + 'evaluation/runs/m8house_d2_unified_%s/' % r; L = np.load(d + 'log.npz')['L']; ev = json.load(open(d + 'd2_d2w.json'))['events']
    t = [e['t'] for e in ev if e['what'] == 'cyl_attach_committed'][0]; q = L[np.searchsorted(L[:, 0], t), 1:10]; T = K.fk(np.r_[0, 0, 0, q[3:]], 'link_tcp'); R0 = T[:3, :3].T @ [0, 0, 1.0]
    print('趟', r, '夾到時夾爪在底盤座標', T[:3, 3].round(3), '夾爪前方向', T[:3, 2].round(2), '（z 分量 0＝水平夾）關節', q[3:].round(2))
    for z in (0.60, 0.70, 0.80):
        row = []
        for x in (0.25, 0.35, 0.45, 0.55):
            for y in (0.0,):
                pa, ep, tl = go(q[3:], np.array([x, y, z]), R0); mg = min((pa[-1] - lo).min(), (hi - pa[-1]).min()); row.append('%s x%.2f 差%.0fmm 歪%.0f° 限位餘%.2f' % ('可' if ep < 2e-3 and tl < 1 and mg > .05 else '否', x, 1e3 * ep, tl, mg))
        print('  高 %.2f：' % z, '；'.join(row))
