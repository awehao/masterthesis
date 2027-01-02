"""快速模擬：PULL_OBS 開對關。卡住＝伸手前在客廳 25 公分內待最久幾秒（離站位 >0.5 m）；抬起＝圓柱抬起的時間。專案根目錄跑。"""
import json, os, glob
import numpy as np
D = os.path.dirname(os.path.abspath(__file__)); R = {}
for l in open(D + '/快速/runs.jsonl'):
    r = json.loads(l); R[r['tag']] = r


def one(tag):
    p = 'evaluation/results/motm_direct/d2/' + tag
    try: d = json.load(open(p + '_d2w.json')); s = json.load(open(p + '_stub.json')); z = np.load(p + '_stub.npz', allow_pickle=True)['rows']
    except Exception as e: return dict(err=repr(e)[:60])              # noqa: BLE001
    ce = d.get('ctrl_events') or []; ev = d.get('events') or []; f = lambda w, E=ev: next((e for e in E if e.get('what') == w), None)   # noqa: E731
    o = {k: R.get(tag, {}).get(k) for k in ('verdict', 'mission_s', 'walk_dmin')}
    ps = f('pick_start', ce); o['pobs'] = [round(e['lam'], 2) for e in ce if e.get('what') == 'pull_obs'][:40]; o['ev'] = [e['what'] for e in ce if 'lift' in str(e.get('what')) or 'attach' in str(e.get('what'))][:4]
    o['lift'] = next((round(e['t'], 1) for e in ce if str(e.get('what')) in ('lift_verified', 'pick_lifted', 'lift_ok')), None)
    if ps:
        b = np.array(ps['base_goal'][:2]); t = z[:, 0].astype(float); P = z[:, 1:3].astype(float); i0 = int(np.searchsorted(t, ps['t'])); T, Q = t[i0:], P[i0:]; best = (0, None)
        for i in range(0, min(len(T), 20000), max(1, len(T) // 400)):
            if T[i] > T[0] + 60: break
            if np.hypot(*(Q[i] - b)) < 0.5 or Q[i][1] > 6: continue
            far = np.nonzero(np.hypot(*(Q[i:] - Q[i]).T) >= 0.25)[0]; k = i + (far[0] if len(far) else len(Q) - i - 1)
            if T[k] - T[i] > best[0]: best = (round(float(T[k] - T[i]), 1), Q[i].round(2).tolist())
        o['stall'] = best; o['t0'] = round(ps['t'], 1)
    return o


for l in open(D + '/快速/清單.txt'):
    tag = l.split()[0]
    if tag in R: print(tag, one(tag))
