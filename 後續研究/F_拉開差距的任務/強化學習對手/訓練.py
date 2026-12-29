#!/usr/bin/env python3
"""SAC（跟 N²M² 用的是同一種學法），環境整批在 GPU 上。用法：訓練.py <輸出資料夾> <種子> <分鐘> [KEY=VAL…]
每 2 分鐘用固定的一批題目考一次（照平均值出招、不加隨機），記在 log.jsonl，存最好的一份。"""
import copy, json, math, os, sys, time
import numpy as np, torch, torch.nn as nn, torch.nn.functional as F
torch.set_num_threads(int(os.environ.get('OMP_NUM_THREADS', '1')))
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
from 環境 import Env, DT
out, seed, mins = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]); C = dict(B=1024, batch=4096, upd=4, buf=2_000_000, lr=3e-4, gam=0.98, tau=0.005, hid=512, warm=50, ev=120, rs=0.3, evB=1024, mode='abs', dev='cuda', obst=1, pi0=0, lrpi=0.0)   # obst＝0 不放障礙；pi0＝前幾圈只練評分網路；lrpi＝策略學習率（0＝同 lr）
C.update({k: type(C[k])(float(v)) if not isinstance(C[k], str) else v for k, v in (a.split('=') for a in sys.argv[4:])})
os.makedirs(out, exist_ok=True); torch.manual_seed(seed); np.random.seed(seed); dev = C['dev']
env = Env(H + '/軌跡.npz', H + '/鏈.npz', int(C['B']), dev, seed, mode=C['mode'], obs=bool(C['obst'])); ev = Env(H + '/軌跡.npz', H + '/鏈.npz', int(C['evB']), dev, 999, mode=C['mode'], obs=bool(C['obst'])); no, na = env.nobs, 3
def mlp(i, o): h = int(C['hid']); return nn.Sequential(nn.Linear(i, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, o))
pi, q1, q2 = mlp(no, 2 * na).to(dev), mlp(no + na, 1).to(dev), mlp(no + na, 1).to(dev); t1, t2 = copy.deepcopy(q1), copy.deepcopy(q2)
la = torch.tensor(math.log(0.1), device=dev, requires_grad=True); op = torch.optim.Adam(pi.parameters(), C['lrpi'] or C['lr']); oq = torch.optim.Adam([*q1.parameters(), *q2.parameters()], C['lr']); ol = torch.optim.Adam([la], C['lr'])
N = int(C['buf']); buf = [torch.zeros(N, k, device=dev) for k in (no, na, 1, no, 1)]; ptr = size = 0


def act(o):
    m, ls = pi(o).chunk(2, -1); s = ls.clamp(-5, 1).exp(); x = m + s * torch.randn_like(m); a = torch.tanh(x)
    return a, (-0.5 * ((x - m) / s) ** 2 - s.log() - 0.919 - torch.log(1 - a ** 2 + 1e-6)).sum(-1, keepdim=True), torch.tanh(m)


@torch.no_grad()
def exam(f):
    ev.g.manual_seed(999); ev.reset(torch.ones(ev.B, dtype=torch.bool, device=dev)); live = torch.ones(ev.B, dtype=torch.bool, device=dev); o = ev.obs(); K = {k: [] for k in ('ep', 'ja', 'live')}; dead = torch.zeros_like(live); fin = torch.full((ev.B,), 9.0, device=dev); fb = fin.clone(); hit = torch.zeros_like(live); ret = torch.zeros(ev.B, device=dev)
    for _ in range(int(ev.n.max())):
        r, d, e, I = ev.step(f(o)); o = ev.obs(); K['ep'].append(I['ep']); K['ja'].append(I['ja'].pow(2).mean(-1)); K['live'].append(live.clone()); ret += r * live
        dead |= d & live; hit |= I['hit'] & live; m = e & live; fin[m] = I['ep'][m]; fb[m] = I['db'][m]; live &= ~(d | e)
        if not live.any(): break
    L = torch.stack(K['live']).float(); ep = torch.stack(K['ep']); m = lambda x: float((x * L).sum() / L.sum()); by = {}
    for k in dict.fromkeys(ev.name): s = torch.tensor(ev.name == k, device=dev)[ev.c]; by[k] = [int(s.sum()), round(float((s & ~dead & (fin < .01) & (fb < .05)).sum() / s.sum()), 3)]
    return dict(ret=float(ret.mean()), ok=float((~dead & (fin < 0.01) & (fb < 0.05)).float().mean()), hit=float(hit.float().mean()), dead=float(dead.float().mean()), ep_mm=1e3 * m(ep), end_mm=1e3 * float(fin[~dead].median()), base_cm=1e2 * float(fb[~dead].median()), jarm=math.sqrt(m(torch.stack(K['ja']))) / DT ** 2, by=by)


if __name__ == '__main__':
    log = open(out + '/log.jsonl', 'a'); json.dump(C, open(out + '/設定.json', 'w')); T0 = time.time(); nxt = 0; best = -1e9; o = env.obs(); it = 0
    follow = lambda oo: None
    while time.time() - T0 < mins * 60:
        with torch.no_grad():
            a = (torch.rand(env.B, 3, device=dev) * 2 - 1) * (.3 if C['mode'] == 'nav' else 1) if it < C['warm'] else act(o)[0]
            r, d, e, _ = env.step(a); o2 = env.obs(); i = torch.arange(ptr, ptr + env.B, device=dev) % N
            for b, x in zip(buf, (o, a, C['rs'] * r[:, None], o2, (d | e)[:, None].float())): b[i] = x
            ptr = (ptr + env.B) % N; size = min(size + env.B, N); m = d | e
            if m.any(): env.reset(m); o2 = env.obs()
            o = o2; it += 1
        if it < C['warm']: continue
        for _ in range(int(C['upd'])):
            j = torch.randint(0, size, (int(C['batch']),), device=dev); s, a, r_, s2, d_ = (b[j] for b in buf); al = la.exp().detach()
            with torch.no_grad(): a2, lp, _ = act(s2); x = torch.cat([s2, a2], -1); y = r_ + C['gam'] * (1 - d_) * (torch.min(t1(x), t2(x)) - al * lp)
            x = torch.cat([s, a], -1); lq = F.mse_loss(q1(x), y) + F.mse_loss(q2(x), y); oq.zero_grad(set_to_none=True); lq.backward(); oq.step()
            if it < C['pi0']:
                with torch.no_grad():
                    for t, q in ((t1, q1), (t2, q2)): torch._foreach_lerp_(list(t.parameters()), list(q.parameters()), C['tau'])
                continue
            ap, lp, _ = act(s); x = torch.cat([s, ap], -1); lpi = (al * lp - torch.min(q1(x), q2(x))).mean(); op.zero_grad(set_to_none=True); lpi.backward(); op.step()
            ll = -(la.exp() * (lp.detach() - na)).mean(); ol.zero_grad(set_to_none=True); ll.backward(); ol.step()
            with torch.no_grad():
                for t, q in ((t1, q1), (t2, q2)): torch._foreach_lerp_(list(t.parameters()), list(q.parameters()), C['tau'])
        if time.time() - T0 >= nxt:
            nxt += int(C['ev']); g = exam(lambda oo: act(oo)[2]); g.update(min=round((time.time() - T0) / 60, 1), it=it, steps=it * env.B, alpha=float(la.exp().detach()), lq=float(lq)); log.write(json.dumps(g, ensure_ascii=False) + '\n'); log.flush()
            print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in g.items() if k != 'by'}, flush=True); torch.save(pi.state_dict(), out + '/last.pt')
            if g['ret'] > best: best = g['ret']; torch.save(pi.state_dict(), out + '/best.pt')
