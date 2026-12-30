#!/usr/bin/env python3
"""看主程式每次叫策略時給了什麼、出了什麼招。用法：看輸入.py <rw_*.pkl>"""
import pickle, sys
import numpy as np
D = []
with open(sys.argv[1], 'rb') as f:
    while True:
        try: D.append(pickle.load(f))
        except EOFError: break
w = np.array([d['w'] for d in D]); print('呼叫', len(D), '次，狀態物件', len({d['sid'] for d in D}), '個；間隔中位 %.1f ms，間隔 <20 ms 的有 %d 次' % (1e3 * np.median(np.diff(w)), (np.diff(w) < .02).sum()))
O = np.array([d['ob'] for d in D]); A = np.array([d['a'] for d in D]); nm = [('手在車上位置', 0, 3), ('手方向', 3, 9)] + [('手目標差%d' % k, 9 + 6 * i, 15 + 6 * i) for i, k in enumerate((1, 5, 10, 20))] + [('底盤參考差10', 33, 36), ('底盤參考差20', 36, 39), ('剩幾拍', 39, 40), ('關節', 40, 46), ('關節速度', 46, 52), ('底盤速度', 52, 55), ('一圈距離', 55, 79), ('一圈距離變化', 79, 103)]
z = np.load(sys.argv[2]) if len(sys.argv) > 2 else None
print('出招每次跳多少（均方根）', np.sqrt((np.diff(A, axis=0) ** 2).mean(0)).round(3))
for n, a, b in nm: print('  %s：範圍 %.2f～%.2f，每次跳 %.3f' % (n, O[:, a:b].min(), O[:, a:b].max(), np.sqrt((np.diff(O[:, a:b], axis=0) ** 2).mean())))
