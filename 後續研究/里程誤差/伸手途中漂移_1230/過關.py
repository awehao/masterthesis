"""Isaac 8 趟確認的過關判定（標準在 ../沒用過的情況_1230/README.md，開跑前定的）。用法：過關.py <這批 isaac.jsonl> <對照 isaac.jsonl（同情況、沒開更新）>
(1) 全部夾到圓柱 (2) 整趟成功 7 趟以上 (3) 夾圓柱那段手臂急動的中位數（同情況配對）不超過 1.1 倍。最後一行印 PASS 或 STOP。"""
import json, sys, math, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K = P.K


def one(j):
    d = M + 'evaluation/runs/m8house_d2_unified_%d/' % j['run']; Z = np.load(d + 'log.npz'); C = list(Z['cols']); L = Z['L']; f = L[:, C.index('finger1')]; tr = json.load(open(d + 'result.json')); xy = (tr.get('cyl') or {}).get('xy0')
    for k in np.where((f[1:] < .0085) & (f[:-1] >= .0085))[0] + 1:
        T = K.fk(L[k, 1:10], 'link_tcp')
        if xy is None or np.hypot(*(np.array(xy) - T[:2, 3])) > .06: continue
        q = L[max(k - 800, 0):k + 100, 4:10]; q = np.apply_along_axis(lambda v: np.convolve(v, np.ones(11) / 11, 'valid'), 0, q); a = np.diff(q, 3, axis=0) * 1e6   # 合爪前 8 秒到後 1 秒；關節角平滑 0.11 秒後微分三次
        return float(np.sqrt((a ** 2).mean())), 1e3 * float(T[:2, 1] @ (np.array(xy) - T[:2, 3]))
    return None, None


rd = lambda f: [json.loads(l) for l in open(f) if l.strip()]
A = [j for j in rd(sys.argv[1]) if j['group'] == 'NM']; B = {(j.get('lay') or 'A', j['seed']): j for j in rd(sys.argv[2]) if j['group'] == 'NM'}; R = []
print('| 情況 | 趟 | 結果 | 夾到圓柱 | 左右偏 mm | 圓柱段手臂急動 | 對照：左右偏 | 對照：急動 |\n|---|---|---|---|---|---|---|---|')
for j in A:
    k = (j.get('lay') or 'A', j['seed']); ev = json.load(open(M + 'evaluation/runs/m8house_d2_unified_%d/d2_d2w.json' % j['run']))['events']; got = any(e['what'] == 'cyl_attach_committed' for e in ev); a, o = one(j); a0, o0 = one(B[k]) if k in B else (None, None); R.append((got, j['verdict'].startswith('OK'), a, a0))
    r = lambda v, n: '—' if v is None else round(v, n); print('|', ' | '.join(map(str, (k[0] + str(k[1]), j['run'], j['verdict'][:28], '是' if got else '否', r(o, 1), r(a, 1), r(o0, 1), r(a0, 1)))), '|')
q = [a / b for _, _, a, b in R if a and b]; c1, c2, c3 = all(r[0] for r in R) and len(R) >= 8, sum(r[1] for r in R) >= 7, bool(q) and float(np.median(q)) <= 1.1
print('夾到 %d／%d、整趟成功 %d、急動比 中位 %.2f（%d 對）' % (sum(r[0] for r in R), len(R), sum(r[1] for r in R), np.median(q) if q else float('nan'), len(q))); print('PASS' if c1 and c2 and c3 else 'STOP')
