"""讓人解除的那一刻，最近的「正在靠近」的行人離多遠、幾秒後會最接近；之後 6 秒有沒有碰到。讀兩次比較的 Isaac 紀錄（起點區的決定沒有存，不在裡面）。"""
import json, numpy as np
off = 8.01; EV = []; nr = 0
for D in ('任務甲_考試', '任務甲_第二次比較'):
    for m in ('new', 'stop', 'holistic', 'rl'):
        for l in open(f'後續研究/F_拉開差距的任務/{D}/{m}/isaac.jsonl'):
            r = json.loads(l)['run']; d = 'evaluation/runs/m8house_d2_unified_%s/' % r
            try: j = json.load(open(d + 'd2_d2w.json')); L = np.load(d + 'log.npz')['L']; G = np.array(json.load(open(d + 'result.json'))['walkers']['log'], float)
            except Exception: continue
            nr += 1; P = G[:, 1:].reshape(len(G), -1, 2); tg = G[:, 0]; B = np.stack([np.interp(tg, L[:, 0], L[:, 1]), np.interp(tg, L[:, 0], L[:, 2])], 1); Q = P - B[:, None]; Dm = np.hypot(Q[:, :, 0], Q[:, :, 1])
            vw = np.gradient(P, tg, axis=0); vb = np.gradient(B, tg, axis=0)
            for e in j['events']:
                if e.get('what') != 'yield_topo_release' or e.get('t_ys') is None: continue
                t = e['t_ys'] + off; i = min(np.searchsorted(tg, t), len(tg) - 1); best = None
                for k in range(P.shape[1]):
                    q, v = Q[i, k], vw[i, k]; s = float(np.hypot(*v)); a = -float(q @ v) / max(s * s, 1e-6)      # 車不動時，幾秒後最接近
                    if s < .1 or a <= 0: continue
                    miss = float(np.hypot(*(q + v * a)))                                                    # 車不動時最近會到多近
                    if best is None or (miss < .9 and a < best[1]): best = (Dm[i, k], a, miss)
                n = np.searchsorted(tg, t + 6); EV.append((best or (9, 9, 9)) + (float(Dm[i:n].min()), r))
E = np.array([e[:4] for e in EV]); print('趟數', nr, '解除次數', len(E))
bad = (E[:, 1] < 5) & (E[:, 2] < .9)
for nm, w in (('解除時行人 5 秒內會走到（車不動的話離 0.9 公尺以內）', bad), ('其他', ~bad)):
    print(nm, '次數 %d｜之後 6 秒碰到人 %d（%.1f%%）｜≤0.65 %d（%.1f%%）' % (w.sum(), (E[w, 3] <= .5505).sum(), 100 * (E[w, 3] <= .5505).mean(), (E[w, 3] <= .65).sum(), 100 * (E[w, 3] <= .65).mean()))
print('碰到的趟', sorted({EV[i][4] for i in np.where(bad & (E[:, 3] <= .5505))[0]}))
