"""把 看一趟.py 的表按「難度×做法」彙整。用法：彙整.py <runs.jsonl> <清單.txt>；趟名 h<難度>_<做法>_<情況>"""
import subprocess, sys, os
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); o = subprocess.run([sys.executable, H + '/看一趟.py', *sys.argv[1:]], capture_output=True, text=True); R = {}
if o.returncode: print(o.stderr[-600:])
for l in o.stdout.splitlines():
    c = [x.strip() for x in l.strip('| ').split('|')]
    if len(c) == 10 and c[0].startswith('h') and '_' in c[0]: h, g, s = c[0].rstrip('r').split('_'); R.setdefault((h, g), {})[s] = c
NM = dict(NM='新版', NH='Holistic', NS='停車操作', T2='傳統 MPC'); f = lambda v, i: [float(x[i]) for x in v if x[1] == '是']
print('| 難度 | 做法 | 成功 | 成功且全程離人 ≥20 cm | 關好門 s 中位 | 車停著 s | 手臂急動 | 被行人碰到 | 其他失敗 |\n|---|---|---|---|---|---|---|---|---|')
for (h, g), d in sorted(R.items(), key=lambda k: (k[0][0], list(NM).index(k[0][1]))):
    v = list(d.values()); ok = [x for x in v if x[1] == '是']; m = lambda i: '%.4g' % np.median(f(v, i)) if ok else '—'
    w = [x for x in v if 'walker' in x[1]]; e = [x[0].split('_')[-1] + ' ' + x[1][2:] for x in v if x[1] != '是' and 'walker' not in x[1]]
    print('|', ' | '.join((h[1:], NM[g], '%d／%d' % (len(ok), len(v)), str(sum(float(x[6]) >= 20 for x in ok)), m(2), m(3), m(4), '%d（%s）' % (len(w), '、'.join(x[0].split('_')[-1] for x in w)) if w else '0', '；'.join(e) or '—')), '|')
