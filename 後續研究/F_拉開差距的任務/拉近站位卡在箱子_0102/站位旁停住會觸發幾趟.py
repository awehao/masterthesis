"""已有紀錄：如果規則是「伸手接近中、離站位 0.25～0.9 m、N 秒內沒移動超過 5 公分 ⇒ 導航目標改成站位」，會在幾趟、什麼時候觸發。專案根目錄跑。"""
import json, os
import numpy as np
from collections import Counter
D = os.path.dirname(os.path.abspath(__file__)); O = json.load(open(D + '/引導點離箱子多近.json'))
for N in (2.0, 3.0, 4.0):
    hit = []
    for o in O:
        p = 'evaluation/runs/m8house_d2_unified_%s/' % o['run']; ev = json.load(open(p + 'd2_d2w.json'))['events']; g = lambda w: next((q['t'] for q in ev if q.get('what') == w), None)   # noqa: E731
        a, z = g('pick_start'), g('pick_lifted'); L = np.load(p + 'log.npz', allow_pickle=True)['L'][::10]; ar = g('pick_base_arrived'); e = ar or z or a + 60
        m = (L[:, 0] >= a) & (L[:, 0] <= e); T, Q = L[m, 0], L[m, 1:3]; r = np.hypot(*(Q - np.array(o['b'])).T); k = int(N * 10)
        for i in range(k, len(T)):
            if .25 < r[i] < .9 and np.hypot(*(Q[i - k:i + 1] - Q[i]).T).max() < .05:
                hit.append((o['run'], o['g'], o['src'].split('/')[1], round(float(T[i] - a), 1), round(float(e - T[i]), 1), round(float(r[i]), 2), ar is not None)); break
    w = np.array([h[4] for h in hit]); print('N＝%.0f 秒：觸發 %d／%d 趟；觸發後原本還要等多久 中位 %.1f、≥5 秒 %d 趟' % (N, len(hit), len(O), np.median(w) if len(w) else 0, (w >= 5).sum()), Counter(h[1] for h in hit))
    if N == 3.0: print(*hit, sep='\n')
