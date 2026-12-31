"""夾起圓柱後往車尾放（BIN_MOVE）這段：圓柱底、手指離地多高；水平離沒登記的箱子多近（箱子高 0.50 m）。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看放盒.py <isaac.jsonl> …"""
import json, os, re, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_wbopt as WB
K = WB.K; HB, TOP = 0.2, 0.50
BOX = {'c1': (0.95, 3.0), 'c2': (0.95, 5.4), 'c3': (-3.495, 9.3), 'c4': (-3.495, 11.3), 'c5': (-1.3, -1.2), 'c6': (1.9, -1.4)}
A = np.linspace(0, 2 * np.pi, 8, endpoint=False)
CY = np.array([[.015 * np.cos(a), .015 * np.sin(a), z] for a in A for z in np.linspace(-.1, .1, 9)]) + [0, 0, .006]   # 圓柱（長 0.20、半徑 0.015），中心比 TCP 高 6 mm


def one(run):
    p = M + 'evaluation/runs/m8house_d2_unified_%s/' % run
    if not os.path.exists(p + 'world.log'): return None
    t0 = t1 = None
    for l in open(p + 'world.log', errors='ignore'):
        if t0 is None and '"phase": "BIN_MOVE"' in l: t0 = float(re.search(r'"t": ([\d.]+)', l)[1])
        elif t0 is not None and '"phase": "BIN_REL"' in l: t1 = float(re.search(r'"t": ([\d.]+)', l)[1]); break
    if t0 is None: return None
    L = np.load(p + 'log.npz', allow_pickle=True)['L']; t1 = t1 or L[-1, 0]; S = L[(L[:, 0] >= t0) & (L[:, 0] <= t1)][::5]
    T0 = K.fk(np.r_[0, 0, 0, S[0][4:10]], 'link_tcp'); Pc = (T0[:3, :3].T @ CY.T).T; near = (9.0, 0, 0, '', 0); zc = 9.0
    for r in S:
        T = K.fk(np.r_[0, 0, 0, r[4:10]], 'link_tcp'); P = (T[:3, :3] @ Pc.T).T + T[:3, 3]
        m = np.hypot(P[:, 0], P[:, 1]) > 0.34                          # 車身上方不算
        if not m.any(): continue
        if r[0] - t0 > 0.12 * (t1 - t0): zc = min(zc, float(P[m, 2].min()))
        c, s = np.cos(r[3]), np.sin(r[3]); W = np.c_[r[1] + c * P[:, 0] - s * P[:, 1], r[2] + s * P[:, 0] + c * P[:, 1], P[:, 2]][m]
        for k, b in BOX.items():
            d = np.hypot(*np.maximum(np.abs(W[:, :2] - np.array(b)) - HB, 0.0).T); i = int(np.lexsort((W[:, 2], np.round(d, 3)))[0])
            if (round(float(d[i]), 3), float(W[i, 2])) < (near[0], near[1] or 9): near = (round(float(d[i]), 3), float(W[i, 2]), r[0] - t0, k, float(np.degrees(r[3])))
    return dict(dur=t1 - t0, near=near, zc=zc)


if __name__ == '__main__':
    for f in sys.argv[1:]:
        for r in map(json.loads, open(f)):
            o = one(r['run'])
            if not o: continue
            d, z, t, k, y = o['near']
            print('%s %d 第 %d 趟 %-34s 放盒 %.1f s｜圓柱底最低 %.3f m｜離箱子 %s 水平 %.2f m（圓柱離箱子最近那點高 %.3f，車頭 %.0f°）%s' % (r['group'], r['seed'], r['run'], r['verdict'][:34], o['dur'], o['zc'], k, d, z, y, ' ← 低於箱頂又在箱子上方' if d < 0.03 and z < TOP + 0.01 else ''))
