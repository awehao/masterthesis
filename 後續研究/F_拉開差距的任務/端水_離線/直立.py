#!/usr/bin/env python3
"""補算（看過「歪 54 度、四種全灑」之後才加的）：假設杯子一直保持直立，只看手的水平加速造成的晃動。
注意：手的軌跡是「把東西歪著放進盒子」的那一段，不是真的端水；只能看哪種做法晃得多，不能當端水的成績。用法：直立.py <輸出.json> <isaac.jsonl> …"""
import json, re, sys, time
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
import importlib; W = importlib.import_module('端水')
K = W.WholeBodyKinematics.from_urdf_file(W.M + '/evaluation/models/omni_bot_wholebody_expanded.urdf'); G = {}
for f in sys.argv[2:]:
    for line in open(f):
        r = json.loads(line); s = '%s%s' % (r.get('lay') or 'A', r['seed']); d = '%s/evaluation/runs/m8house_d2_unified_%d/' % (W.M, r['run'])
        t = re.findall(r't=([\d.]+) (cyl_attach_fixed_joint|obj_detach_fixed_joint) \{\'obj\': \'/World/cyl\'', open(d + 'sim.log').read())
        if len(t) < 2: continue
        L = np.load(d + 'log.npz')['L']; L = L[(L[:, 0] >= float(t[0][0])) & (L[:, 0] <= float(t[1][0]) + 1e-6)][:, :10]
        P = np.array([K.fk(q, 'link_tcp')[:3, 3] for q in L[:, 1:10]]); A = np.zeros_like(P); A[1:-1] = (P[2:] - 2 * P[1:-1] + P[:-2]) / W.DT ** 2
        o = {}
        for nm, (rr, hh, z) in {'杯35': (.035, .08, .01), '杯30': (.030, .07, .01), '碗60': (.060, .05, .01), '杯35阻尼3%': (.035, .08, .03)}.items():
            o[nm] = float(W.slosh(A[:, :2], rr, hh, z).max() * 1e3)
        G.setdefault(r['group'], {}).setdefault(s, o); time.sleep(.2)
json.dump(G, open(sys.argv[1], 'w'), ensure_ascii=False)
C = sorted(set.intersection(*[set(v) for v in G.values()])); print('共同情況', len(C))
from scipy.stats import wilcoxon
for nm in ('杯35', '杯30', '碗60', '杯35阻尼3%'):
    print(nm)
    b = np.array([G['NM'][s][nm] for s in C])
    for g, n in (('O', '原版'), ('NS', '停車操作'), ('NH', 'Holistic'), ('NM', '新版')):
        h = np.array([G[g][s][nm] for s in C])
        print('  %-8s 晃高 中位 %.1f mm 最大 %.1f｜>5mm %d >10mm %d >15mm %d /%d｜對新版 %s' % (n, np.median(h), h.max(), (h > 5).sum(), (h > 10).sum(), (h > 15).sum(), len(C), '' if g == 'NM' else 'p=%.1e，比新版低 %d 種' % (wilcoxon(h, b).pvalue, (h < b).sum())))
