#!/usr/bin/env python3
"""杯子直立端到底盤附近各位置時，手臂離自己和車身最近多少。用 端得直嗎.py 的走法（夾到那一刻出發、走直線、杯子直立），距離用原本的自碰模型（bottle_s1_geom.C.self_clear，夾爪閉著）。
門檻 8.3 mm：手腕兩節（link4、link6）本來就靠得近，瓶子實驗在 Isaac 走過、沒碰到的最小值是 8.39 mm。第一次跑我隨手寫 20 mm，連夾到當下（13–14 mm）都不合格，看到後改成這個。
圓柱本身（半徑 1.9 公分、高 10 公分左右）沒算進去。用法：端著會碰到自己嗎.py <趟號…>"""
import io, contextlib, json, os, sys, time
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); runs = sys.argv[1:]; sys.argv = sys.argv[:1]
with contextlib.redirect_stdout(io.StringIO()):
    from 端得直嗎 import go, K, M, lo, hi
    import bottle_s1_geom as G
for r in runs:
    d = M + 'evaluation/runs/m8house_d2_unified_%s/' % r; L = np.load(d + 'log.npz')['L']; ev = json.load(open(d + 'd2_d2w.json'))['events']
    t = [e['t'] for e in ev if e['what'] == 'cyl_attach_committed'][0]; q = L[np.searchsorted(L[:, 0], t), 1:10]; T = K.fk(np.r_[0, 0, 0, q[3:]], 'link_tcp'); R0 = T[:3, :3].T @ [0, 0, 1.0]
    print('趟 %s 夾到時離自己 %.0f mm' % (r, 1e3 * G.C.self_clear(np.r_[0, 0, 0, q[3:]], 0.0038)[0])); t0 = time.time()
    for z in (0.60, 0.70, 0.80):
        for y in (-0.2, 0.0, 0.2):
            row = []
            for x in (0.25, 0.35, 0.45, 0.55):
                pa, ep, tl = go(q[3:], np.array([x, y, z]), R0); mg = min((pa - lo).min(), (hi - pa).min()); c = min((G.C.self_clear(np.r_[0, 0, 0, p], 0.0038) for p in pa[::5]), key=lambda v: v[0])
                row.append('%s %3.0f mm（%s）' % ('可' if ep < 2e-3 and tl < 1 and mg > .02 and c[0] > .0083 else '否', 1e3 * c[0], '到不了' if ep >= 2e-3 or tl >= 1 else '%s' % (c[1],)))
            print('  高 %.1f 左右 %+.1f：' % (z, y), ' | '.join(row), flush=True)
    print('  %.0f 秒' % (time.time() - t0))
