"""PICK_VIA_NOW 開著的 Isaac 11 種，跟已有的紀錄比（標準在 README）。專案根目錄跑。"""
import glob, json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation/b_weight', M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import isaac_cmp as I
D = os.path.dirname(os.path.abspath(__file__)); F = os.path.dirname(D)


def one(r):
    p = 'evaluation/runs/m8house_d2_unified_%s/' % r['run']; ev = json.load(open(p + 'd2_d2w.json'))['events']; g = lambda w: next((e for e in ev if e.get('what') == w), None)   # noqa: E731
    try: who = str(((json.load(open(p + 'result.json')).get('latch') or {}).get('who')) or '')
    except Exception: who = ''                                        # noqa: BLE001
    dm = r.get('walk_dmin') or 9; o = dict(run=r['run'], v=r['verdict'][:28], touch=dm <= .55 or 'walker' in who, T=r.get('mission_s'), ja=(I.extra(r) or {}).get('ja'))
    S = [json.loads(l[l.index('{'):]) for l in open(p + 'sup.log') if '{' in l and ('"pick_goal"' in l or '"pick_via_now"' in l)]
    o['via'] = next(([[round(a, 2) for a in v] for v in e['via']] for e in S if e['what'] == 'pick_goal' and e.get('side')), None); o['now'] = next(({k: e.get(k) for k in ('d', 'len_old', 'len_new', 'old', 'err') if e.get(k) is not None} for e in S if e['what'] == 'pick_via_now'), None)
    a, z = g('pick_start'), g('pick_lifted'); o['lift'] = z and round(z['t'], 1); o['s2l'] = z and round(z['t'] - a['t'], 1)
    if a:
        b = np.array(a['base_goal'][:2]); L = np.load(p + 'log.npz', allow_pickle=True)['L']; m = (L[:, 0] >= a['t'] - 3) & (L[:, 0] <= (z['t'] if z else a['t'] + 60)); T, Q = L[m, 0][::10], L[m, 1:3][::10]; best = (0.0, None)
        for i in range(0, len(T), 5):
            if Q[i][1] > 6 or np.hypot(*(Q[i] - b)) < .5: continue
            far = np.nonzero(np.hypot(*(Q[i:] - Q[i]).T) >= 0.25)[0]; k = i + (far[0] if len(far) else len(Q) - i - 1)
            if T[k] - T[i] > best[0]: best = (round(float(T[k] - T[i]), 1), Q[i].round(2).tolist())
        o['stall'] = best
    return o


if __name__ == '__main__':
    sub = sys.argv[1] if len(sys.argv) > 1 else 'isaac'; N = [json.loads(l) for l in open('%s/%s/isaac.jsonl' % (D, sub))]; old = {}
    for f in ('四種做法_隨機時間_0102/new', '四種做法_隨機時間_0102/holistic', '行人時間範圍_0101/new', '任務甲_第二次比較/new'):
        for l in open('%s/%s/isaac.jsonl' % (F, f)): r = json.loads(l); old.setdefault((r['group'], r['seed']), r)
    df = []
    for r in N:
        a = one(r); b = one(old[(r['group'], r['seed'])]); print(r['group'], r['seed'], '改後', a); print('        ', '原來', b)
        if r['seed'] in (1401, 1402, 1403, 1404, 1406, 1407): df.append((r['seed'], a['v'].startswith('OK') and not a['touch'], None if not (a['lift'] and b['lift']) else round(a['lift'] - b['lift'], 1), None if a['ja'] is None or b['ja'] is None else round(a['ja'] - b['ja'], 2)))
    print('沒卡過的：', df); print('成功而且沒碰到人', sum(d[1] for d in df), '／', len(df), '抬起時間差中位', np.median([d[2] for d in df if d[2] is not None] or [np.nan]), '急動差中位', np.median([d[3] for d in df if d[3] is not None] or [np.nan]))
