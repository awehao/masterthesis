#!/usr/bin/env python3
"""同一串輸入，只換掉「一圈距離」那部分，看出招還跳不跳。用法：換輸入.py <rw_*.pkl> <策略.npz>"""
import pickle, sys
import numpy as np
sys.path[:0] = ['/home/howardchen/masterthesis/evaluation', '/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import rl_base as R
D = []
with open(sys.argv[1], 'rb') as f:
    while True:
        try: D.append(pickle.load(f))
        except EOFError: break
P = R.Policy(sys.argv[2]); O = np.array([d['ob'] for d in D]); rms = lambda A: np.sqrt((np.diff(A, axis=0) ** 2).mean(0)).round(3)
print('原本', rms(np.array([P(o) for o in O])))
a = O.copy(); a[:, 79:] = 0; print('距離變化設 0', rms(np.array([P(o) for o in a])))
a = O.copy(); a[:, 55:79] = 1; a[:, 79:] = 0; print('當成旁邊沒東西', rms(np.array([P(o) for o in a])))
for rr in (0.12, 0.17, 0.22):
    ry = np.array([R.rays(d['q'], [dict(x=x, y=y, radius=max(r, rr)) for x, y, r in d['o']]) for d in D]); a = O.copy(); a[:, 55:79] = ry; a[:, 79:] = 0; b = a.copy(); b[1:, 79:] = np.diff(ry, axis=0) * 10
    print('障礙點放大到半徑 %.2f：變化設 0' % rr, rms(np.array([P(o) for o in a])), '變化照算', rms(np.array([P(o) for o in b])), '一圈距離每次跳 %.3f' % np.sqrt((np.diff(ry, axis=0) ** 2).mean()))
o = D[len(D) // 2]['o']; print('障礙', len(o), '個，例', [tuple(np.round(x, 2)) for x in sorted(o, key=lambda v: np.hypot(v[0] - D[len(D) // 2]['q'][0], v[1] - D[len(D) // 2]['q'][1]))[:8]])
