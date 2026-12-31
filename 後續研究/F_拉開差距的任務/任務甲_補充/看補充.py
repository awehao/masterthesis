"""補充對照（新版只把行人當成不動）對新版；以及六組的「成功而且沒有碰到人」。車半徑 0.30＋人半徑 0.25：中心距離 ≤0.55 公尺＝碰到（模擬器有時不回報接觸力，所以看距離）。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看補充.py"""
import json, math, os
D = os.path.dirname(os.path.abspath(__file__)); E = os.path.join(D, '..', '任務甲_考試')
P = [('新版', E + '/new'), ('停車操作', E + '/stop'), ('Holistic', E + '/holistic'), ('強化學習', E + '/rl'), ('傳統 MPC', E + '/mpc'), ('行人當成不動', D + '/static')]
A = {n: {r['seed']: r for r in map(json.loads, open(f + '/isaac.jsonl'))} for n, f in P}
ok = lambda r: r['verdict'].startswith('OK'); hit = lambda r: r.get('walk_dmin') is not None and r['walk_dmin'] <= 0.55; clean = lambda r: ok(r) and not hit(r)
def mc(b, c): n = b + c; return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n)
for n, _ in P:
    s = '%s %d 趟：成功 %d，成功而且沒碰到人 %d，車身碰到人的趟（含失敗）%d' % (n, len(A[n]), sum(map(ok, A[n].values())), sum(map(clean, A[n].values())), sum(map(hit, A[n].values())))
    if n != '新版':
        for lb, g in (('成功', ok), ('成功且沒碰到人', clean), ('車身沒碰到人', lambda r: not hit(r))):
            b = sum(g(A['新版'][k]) and not g(A[n][k]) for k in A[n]); c = sum(g(A[n][k]) and not g(A['新版'][k]) for k in A[n]); s += '；%s 新版勝／它勝 %d／%d p＝%.4g' % (lb, b, c, mc(b, c))
    print(s)
