"""快速模擬：開對關。用法 看快速.py [pvia]（pvia＝途經點重看，在 快速2；不寫＝第一個沒過的改法）。停最久＝從選好站位到抬起之間，在客廳（y<6）25 公分內待最久幾秒，而且離站位 >0.5 m；抬起＝從選好站位到抬起圓柱幾秒。專案根目錄跑。"""
import json, os, sys
import numpy as np
D = os.path.dirname(os.path.abspath(__file__)); R = {}; ON = sys.argv[1] if len(sys.argv) > 1 else 'poon'
for f in ('快速', '快速2'):
    if os.path.exists('%s/%s/runs.jsonl' % (D, f)):
        for l in open('%s/%s/runs.jsonl' % (D, f)):
            r = json.loads(l); R[r['tag'].rstrip('r')] = r


def one(tag):
    r = R[tag]; p = 'evaluation/results/motm_direct/d2/' + r['tag']; d = json.load(open(p + '_d2w.json')); z = np.load(p + '_stub.npz', allow_pickle=True)['rows']; ev = d['events']
    f = lambda w: next((e for e in ev if e.get('what') == w), None); ps, pl = f('pick_start'), f('pick_lifted'); sent = next((json.loads(x[x.index('{'):]) for x in open(p + '.sup.log') if '"pick_goal"' in x and '{' in x), None)   # noqa: E731
    o = dict(ok=r['ok'], why=[w for w in r['why'] if 'abort' in w or 'coll' in w], start=ps and round(ps['t'], 1), lift=pl and round(pl['t'], 1), T=r.get('T_mission'), ja=(r['ops'].get('cyl') or {}).get('jerk_arm_rms'))
    vn = next((json.loads(x[x.index('{'):]) for x in open(p + '.sup.log') if '"pick_via_now"' in x and '{' in x), None); o['via_now'] = vn and {k: vn.get(k) for k in ('d', 'len_old', 'len_new', 'old', 'err') if vn.get(k) is not None}   # noqa: E731
    o['via'] = sent and len(sent.get('via') or []); o['sel'] = sent and sent['t']; o['base'] = ps and ps['base_goal'][:2]
    if ps:
        b = np.array(ps['base_goal'][:2]); t = z[:, 0].astype(float); Q = z[:, 1:3].astype(float); m = (t >= ps['t'] - 15) & (t <= (pl['t'] if pl else ps['t'] + 60)); T, Q = t[m][::10], Q[m][::10]; best = (0.0, None)
        for i in range(0, len(T), 5):
            if Q[i][1] > 6 or np.hypot(*(Q[i] - b)) < 0.5: continue
            far = np.nonzero(np.hypot(*(Q[i:] - Q[i]).T) >= 0.25)[0]; k = i + (far[0] if len(far) else len(Q) - i - 1)
            if T[k] - T[i] > best[0]: best = (round(float(T[k] - T[i]), 1), Q[i].round(2).tolist())
        o['stall'] = best
    return o


if __name__ == '__main__':
    S = [l.split()[1] for l in open(D + '/快速/清單.txt') if l.startswith('poon') and ON + '_' + l.split()[1] in R]; df = []
    for s in S:
        a, b = one(ON + '_' + s), one('pooff_' + s); print(s, '開', a); print('    ', '關', b)
        if a['lift'] and b['lift']: df.append((s, round(a['lift'] - b['lift'], 1), round(a['ja'] - b['ja'], 2)))
    print('抬起時間 開−關（秒，從整趟起點算）、圓柱段手臂急動 開−關'); print(df)
    n = [x for x in df if x[0].startswith('14') and x[0] not in ('1405', '1420')]; print('沒卡過的', len(n), '種中位數', np.median([x[1] for x in n]), np.median([x[2] for x in n]), '｜全部', np.median([x[1] for x in df]))
