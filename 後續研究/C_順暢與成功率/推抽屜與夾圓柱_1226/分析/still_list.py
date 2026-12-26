"""整趟裡「車停著、手在動」和「車手都不動」每一次出現在哪、多久（讀 Isaac 一趟的 d2_d2w）。用法：still_list.py RUN..."""
import json, sys, collections, numpy as np
E = '/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'
def one(run, show=True):
    d = np.load(E % run + 'd2_d2w.npz', allow_pickle=True); c = [str(x) for x in d['cols']]; R = d['rows'][::5]; ev = json.load(open(E % run + 'd2_d2w.json'))['events']
    t = R[:, 0]; ix = {n: i for i, n in enumerate(c)}
    x, y, yaw = (R[:, ix[n]] for n in (c[1], c[2], c[3])); q = R[:, 4:10]; k, dt = np.ones(7) / 7, float(np.median(np.diff(t)))
    v = np.r_[np.hypot(np.diff(x), np.diff(y)) / np.diff(t), 0]; w = np.r_[np.abs(np.diff(np.unwrap(yaw))) / np.diff(t), 0]; qd = np.r_[np.abs(np.diff(q, axis=0)).max(1) / np.diff(t), 0]; v, w, qd = (np.convolve(z, k, 'same') for z in (v, w, qd))
    t0 = [e['t'] for e in ev if e['what'] == 'd2_takeover'][0]; te = t[-1]
    P = [(t0, '走到門把', '')]; obj = ''
    for e in ev:
        a = e['what']
        if a == 'bind_committed': P.append((e['t'], '開門', ''))
        elif a == 'release_committed': P.append((e['t'], '穿門', ''))
        elif a in ('pick_start', 'pick_phase'): P.append((e['t'], e.get('phase') or 'START', str(e.get('obj') or e.get('task') or e.get('ctl') or '')))
    P.sort(key=lambda z: z[0]); T = np.array([p[0] for p in P]); st, am = (v < 0.02) & (w < 0.03) & (t >= t0), qd > 0.05
    lab = np.maximum(np.searchsorted(T, t, 'right') - 1, 0); out = []
    for kind, m in (('手動', st & am), ('都停', st & ~am)):
        for j in range(len(P)):
            s = m & (lab == j); n = dt * s.sum()
            if n >= 0.4: out.append((P[j][0], P[j][1], P[j][2], kind, n))
    out.sort(); tot = {a: dt * m.sum() for a, m in (('手動', st & am), ('都停', st & ~am))}
    if show:
        print('== 第 %s 趟：%s' % (run, c[:12])); print('   合計', {a: round(b, 1) for a, b in tot.items()}, '整段', round(te - t0, 1))
        for o in out: print('   t%6.1f %-10s %-10s %s %.1f s' % o)
    return out, tot
if __name__ == '__main__':
    for r in sys.argv[1:]: one(r)
