#!/usr/bin/env python3
"""完整任務替身：車子因為離牆、家具太近被限速的時間，其中多少旁邊其實有空間（12/25）。
用法：cd evaluation; set -a; . ../mission/config/task.env; set +a; /usr/bin/python3 b_weight/near_wall.py TAG..."""
import sys, os, json, numpy as np
sys.path[:0] = ['/home/howardchen/masterthesis/evaluation/motm_b', '/home/howardchen/masterthesis/evaluation']; os.environ.setdefault('D2_YIELD_SIDE', '0')
import door_pass_ctrl as P
W = P.W; D = '/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
sh, _ = W._static(); BX = [(np.asarray(c, float), np.asarray(R, float), np.asarray(hs, float)) for _, c, R, hs in sh if W.base_level(c, R, hs)]; RB = float(W.DOC.RB)
def clr(xy):
    xy = np.atleast_2d(xy); d = np.full(len(xy), 9.0)
    for c, R, h in BX:
        p = np.c_[xy, np.full(len(xy), c[2])] - c; q = np.abs(p @ R) - h; d = np.minimum(d, np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))
    return d - RB
print('限速門檻', P.NEAR_D, 'm 內 →', P.NEAR_V, 'm/s；漸變', P.CAP_BLEND, '到', P.CAP_TOP)
for tag in sys.argv[1:]:
    ev = json.load(open(D + tag + '_d2w.json'))['events']; R = np.load(D + tag + '_stub.npz')['rows'][::10]; t, q = R[:, 0], R[:, 1:4]; dt = float(np.median(np.diff(t)))
    PH = [(e['t'], e.get('phase')) for e in ev if e['what'] in ('pick_phase', 'pass_phase')]; T = np.array([p[0] for p in PH]); ph = [PH[max(np.searchsorted(T, x, 'right') - 1, 0)][1] for x in t]
    v = np.r_[np.hypot(*np.diff(q[:, :2], axis=0).T) / np.diff(t), 0]; d = clr(q[:, :2]); drive = np.array([p in ('RETURN', 'DRIVE', 'BIN_STOW', 'STOW', 'CARRY') for p in ph]) & (v > 0.05)
    slow = drive & (d < P.NEAR_D + P.CAP_BLEND)
    # 旁邊 25 cm 內有沒有離牆更遠、可以不限速的位置（左右各找）
    n = np.c_[-np.sin(np.arctan2(np.gradient(q[:, 1]), np.gradient(q[:, 0]))), np.cos(np.arctan2(np.gradient(q[:, 1]), np.gradient(q[:, 0])))]
    best = np.max([clr(q[:, :2] + s * n) for s in np.arange(-0.30, 0.31, 0.05)], axis=0); av = slow & (best > P.NEAR_D + 0.6 * P.CAP_BLEND)
    lost = lambda m: float(((1 - v[m] / 0.26).clip(0) * dt).sum())
    print(f"{tag:11s} 行駛 {drive.sum() * dt:5.1f} s，離牆近 {slow.sum() * dt:5.1f} s（少走 {lost(slow):4.1f} s 的路），其中旁邊 30 cm 內有空間 {av.sum() * dt:5.1f} s（{lost(av):4.1f} s）", flush=True)
