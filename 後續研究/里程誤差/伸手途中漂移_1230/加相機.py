"""光達修正＋伸手途中持續看圓柱：用有里程誤差的 Isaac 實跑紀錄（當時的相機量測、控制器以為的位置、真的位置）算，如果抓取點跟著更新，合爪那一刻抓取點在夾爪左右方向差多少。
只看一次＝現在的做法。更新照 b_d2_node.py 的 _pick_upd_in：先 4 公分、收過 3 筆後 1.2 公分的界線；新量測權重 0.7；手腕相機離圓柱不到 0.20 m 不採用；平移速度上限 4 cm/s。
用法：加相機.py <isaac.jsonl…>"""
import sys, json, math, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K = P.K
def T_(p): c, s = math.cos(p[2]), math.sin(p[2]); return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.]])
def upd(ob, e0, t0, tc, G1=.04, G2=.012, A=.7, LAT=.10, V=.04):
    d = np.zeros(2); ok = rr = 0; tl = t0; ev = []; n = 0
    for t, p in ob:
        e = p - e0 - d; g = (G1 if ok < 3 or rr >= 3 else G2) + .01 * max(t - tl, 0)
        if np.hypot(*e) > g: rr += 1; continue
        ok += 1; rr = 0; tl = t; d = d + (1. if ok == 1 else A) * e; ev.append((t + LAT, d.copy()))
    x = np.zeros(2); g = np.zeros(2); t1 = t0
    for t, gn in ev + [(tc, None)]:
        t = min(t, tc); e = g - x; m = np.hypot(*e); x = x + e * min(1., V * (t - t1) / m) if m > 1e-9 else x; t1 = t
        if gn is not None and t < tc: g = gn
    return x, ok, (tc - tl)
R = []
for f in sys.argv[1:]:
    for l in open(f):
        j = json.loads(l); d = M + 'evaluation/runs/m8house_d2_unified_%d/' % j['run']
        if j['group'] != 'NM': continue
        try:
            ev = json.load(open(d + 'd2_d2w.json'))['events']; lo = np.array(json.load(open(d + 'odo.json'))['log']); fm = json.load(open(d + 'frames_meta.json'))['frames']; res = json.load(open(d + 'result.json')); sup = json.load(open(d + 'sup.json'))
        except Exception as x: print(j['run'], '缺', str(x)[:80]); continue
        L = np.load(d + 'log.npz')['L']; c = [e for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE']; a = [e for e in ev if e['what'] == 'pick_app']; es = [e for e in sup['events'] if e['what'] == 'pick_estimate']
        if not c or not a or not es: continue
        tc = c[0]['t'] + .3; ta = a[0]['t']; te = es[0]['t']; xy = (res.get('cyl') or {}).get('xy0') or res.get('cyl_xy')
        i = min(np.searchsorted(lo[:, 0], tc), len(lo) - 1); X = lambda i: T_(lo[i, 4:7]) @ np.linalg.inv(T_(lo[i, 1:4])); tru = (X(i) @ np.r_[xy, 1.])[:2]      # 合爪時，真的圓柱在控制器座標的位置
        q = L[min(np.searchsorted(L[:, 0], tc), len(L) - 1), 1:10].copy(); q[:3] = lo[i, 4:7]; y = K.fk(q, 'link_tcp')[:3, 1]; y = y[:2] / np.hypot(*y[:2])
        ob = []; raw = []
        for z in fm:
            if z.get('t_obs') is None or not z.get('cyl') or z['cyl'].get('p') is None: continue
            p = np.array(z['cyl']['p'][:3], float); C = np.array(z['cam_T_fk'], float) if z.get('cam_T_fk') is not None else None; src = z.get('src') or 'wrist'; dep = abs(float((p - C[:3, 3]) @ C[:3, 2])) if C is not None else 9.; k = min(np.searchsorted(lo[:, 0], z['t_obs']), len(lo) - 1)
            raw.append((z['t_obs'], src, dep, *(1e3 * (p[:2] - (X(k) @ np.r_[xy, 1.])[:2])), *(1e3 * (p[:2] - (xy if len(xy) else 0)))))
            if ta <= z['t_obs'] <= tc and not (src != 'base' and dep < .20): ob.append((z['t_obs'], p[:2]))
        pre = [r for r in raw if te - 1.6 <= r[0] <= te]; ec = np.array(es[0]['c_map'][:2]); e0 = np.median([np.array(r[3:5]) / 1e3 + (X(min(np.searchsorted(lo[:, 0], r[0]), len(lo) - 1)) @ np.r_[xy, 1.])[:2] for r in pre[-8:]], 0) if pre else ec
        x, n, gap = upd(ob, e0, ta, tc); e1 = 1e3 * (e0 - tru); e2 = 1e3 * (e0 + x - tru); R.append((j['run'], e1 @ y, e2 @ y, np.hypot(*e1), np.hypot(*e2), n, gap, any(e['what'] == 'cyl_attach_committed' for e in ev)))
        if j['run'] in (1284, 1273): print(j['run'], '相機量測 [離合爪秒, 相機, 深度, 對控制器座標的誤差 xy, 對真座標的誤差 xy]'); [print('   %.1f %s %.2f  %.1f %.1f | %.1f %.1f' % (tc - r[0], *r[1:])) for r in raw if ta - 3 <= r[0] <= tc][::3]
A = np.array([r[1:7] for r in R]); f = lambda a: '標準差 %.1f 平均 %.1f 最大 %.1f 超過 8 mm %d、超過 5 mm %d' % (a.std(), a.mean(), abs(a).max(), (abs(a) > 8).sum(), (abs(a) > 5).sum())
print('n=%d 左右方向（mm）' % len(A)); print('  只看一次：', f(A[:, 0])); print('  跟著更新：', f(A[:, 1])); print('平面距離中位 %.1f → %.1f，最大 %.1f → %.1f；更新筆數中位 %.0f，最後一筆離合爪 中位 %.1f 最大 %.1f s' % (np.median(A[:, 2]), np.median(A[:, 3]), A[:, 2].max(), A[:, 3].max(), np.median(A[:, 4]), np.median(A[:, 5]), A[:, 5].max()))
for r in R:
    if not r[7] or abs(r[2]) > 5: print('  ', r[0], '左右 %.1f → %.1f，筆數 %d，最後一筆離合爪 %.1f s' % (r[1], r[2], r[5], r[6]), '' if r[7] else '（實際沒夾到）')
