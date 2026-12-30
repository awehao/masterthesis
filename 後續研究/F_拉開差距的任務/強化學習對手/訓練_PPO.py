#!/usr/bin/env python3
"""PPO（大量平行環境常用的學法）。用法：訓練_PPO.py <輸出資料夾> <種子> <分鐘> [KEY=VAL…]
12/30：SAC 在顯示卡上大批量練會越練越差（導航加修正 85% → 28%）⇒ 改用 PPO。策略網路形狀、看到的東西、出招範圍都跟 SAC 版一樣；看到的東西的正規化直接併進第一層，匯出.py 不用改。"""
import copy, json, math, os, sys, time
import numpy as np, torch, torch.nn as nn, torch.nn.functional as F
torch.set_num_threads(int(os.environ.get('OMP_NUM_THREADS', '1')))
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
from 環境 import Env
out, seed, mins = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
C = dict(B=4096, T=32, ep=4, mb=4, lr=3e-4, gam=0.98, lam=0.95, clip=0.2, ent=0.0, std0=-1.2, kl=0.012, hid=256, ev=60, evB=1024, rs=0.1, mode='abs', dev='cuda', obst=1, dr=0, w_near=0.6, w_sm=0.0, w_fine=0.0, v2=0, lsmin=-3.5, w_db=0.1, leaf=0)
C.update({k: type(C[k])(float(v)) if not isinstance(C[k], str) else v for k, v in (a.split('=') for a in sys.argv[4:])})
os.makedirs(out, exist_ok=True); torch.manual_seed(seed); np.random.seed(seed); dev = C['dev']; mk = lambda B, s: Env(H + '/軌跡.npz', H + '/鏈.npz', int(B), dev, s, mode=C['mode'], obs=bool(C['obst']), dr=C['dr'], w_near=C['w_near'], w_sm=C['w_sm'], w_fine=C['w_fine'], v2=C['v2'], w_db=C['w_db'], leaf=C['leaf'])
env, ev = mk(C['B'], seed), mk(C['evB'], 999); no, na = env.nobs, 3
def mlp(i, o): h = int(C['hid']); return nn.Sequential(nn.Linear(i, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, o))
pi, V = mlp(no, 2 * na).to(dev), mlp(no, 1).to(dev); ls = nn.Parameter(torch.full((na,), float(C['std0']), device=dev))
with torch.no_grad(): pi[-1].weight.mul_(0.01); pi[-1].bias.zero_()                    # 一開始出招接近 0（導航加修正 ⇒ 先照導航走）
opt = torch.optim.Adam([*pi.parameters(), *V.parameters(), ls], C['lr']); mu, var, cnt = torch.zeros(no, device=dev), torch.ones(no, device=dev), 1e-4
nz = lambda o: ((o - mu) / (var.sqrt() + 1e-3))
lp_ = lambda x, m: (-0.5 * ((x - m) / ls.exp()) ** 2 - ls - 0.919).sum(-1)


def folded():
    """把正規化併進第一層，存成跟 SAC 版一樣的網路。"""
    s = copy.deepcopy(pi.state_dict()); d = var.sqrt() + 1e-3; w = s['0.weight']; s['0.bias'] = s['0.bias'] - w @ (mu / d); s['0.weight'] = w / d; return s


@torch.no_grad()
def exam(f):
    ev.g.manual_seed(999); B = ev.B; ev.reset(torch.ones(B, dtype=torch.bool, device=dev)); live = torch.ones(B, dtype=torch.bool, device=dev); dead, hit = torch.zeros_like(live), torch.zeros_like(live)
    o = ev.obs(); ret = torch.zeros(B, device=dev); fin, fb = torch.full((B,), 9., device=dev), torch.full((B,), 9., device=dev); s = n = j = 0.; bj = torch.zeros(3, device=dev); near = [0., 0.]
    for _ in range(int(ev.n.max()) + 20):
        r, d, e, I = ev.step(f(o)); o = ev.obs(); ret += r * live; s += float((I['ep'] * live).sum()); j += float((I['ja'].pow(2).mean(-1) * live).sum()); n += float(live.sum()); bj += (I['du'].pow(2) * live[:, None]).sum(0)
        w5 = live & (ev.n[ev.c] - ev.S['k'] <= (0 if C['v2'] else 15)); near[0] += float((w5 & (I['ep'] < .004)).sum()); near[1] += float(w5.sum())   # 段落最後 0.75 s：手差 4 mm 內的比例
        dead |= d & live; hit |= I['hit'] & live; m = e & live; fin[m] = I['ep'][m]; fb[m] = I['db'][m]; live &= ~(d | e)
        if not live.any(): break
    good = ~dead & (fin < .01) & (fb < .05); by = {}
    for k in dict.fromkeys(ev.name): q = torch.tensor(ev.name == k, device=dev)[ev.c]; by[k] = [int(q.sum()), round(float((q & good).sum() / q.sum()), 3), round(float((q & hit).sum() / q.sum()), 3)]
    return dict(ret=float(ret.mean()), ok=float(good.float().mean()), hit=float(hit.float().mean()), dead=float(dead.float().mean()), ep_mm=1e3 * s / n, end_mm=1e3 * float(fin[~dead].median()), base_cm=1e2 * float(fb[~dead].median()), ja2=j / n, fine=near[0] / max(near[1], 1), du=[round(float(v), 4) for v in (bj / n).sqrt()], by=by)


log = open(out + '/log.jsonl', 'a'); json.dump(C, open(out + '/設定.json', 'w')); T0 = time.time(); nxt = 0; best = -1e9; it = 0; B, T = int(C['B']), int(C['T']); lr = C['lr']; o = env.obs()
if C['mode'] == 'nav': print('不修正、照導航走', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in exam(lambda q: torch.zeros(q.shape[0], 3, device=dev)).items() if k != 'by'}, flush=True)
while time.time() - T0 < mins * 60:
    if time.time() - T0 >= nxt:
        nxt += int(C['ev']); g = exam(lambda q: torch.tanh(pi(nz(q))[:, :na])); g.update(min=round((time.time() - T0) / 60, 1), it=it, steps=it * B * T, std=[round(float(v), 3) for v in ls.exp()], lr=lr); log.write(json.dumps(g, ensure_ascii=False) + '\n'); log.flush()
        print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in g.items() if k != 'by'}, flush=True); torch.save(folded(), out + '/last.pt')
        if g['ret'] > best: best = g['ret']; torch.save(folded(), out + '/best.pt')
    O, X, L, R, D, W = [], [], [], [], [], []
    with torch.no_grad():
        for _ in range(T):
            m_, v_ = o.mean(0), o.var(0); n_ = o.shape[0]; dl = m_ - mu; tot = cnt + n_; var = (var * cnt + v_ * n_ + dl ** 2 * cnt * n_ / tot) / tot; mu = mu + dl * n_ / tot; cnt = min(tot, 2e8)
            z = nz(o); m = pi(z)[:, :na]; x = m + ls.exp() * torch.randn_like(m); O.append(o); X.append(x); L.append(lp_(x, m)); W.append(V(z)[:, 0])
            r, d, e, _ = env.step(torch.tanh(x)); dn = d | e; R.append(C['rs'] * r); D.append(dn.float())
            if dn.any(): env.reset(dn)
            o = env.obs()
        nv = V(nz(o))[:, 0]; adv = torch.zeros(T, B, device=dev); g_ = torch.zeros(B, device=dev)
        for k in reversed(range(T)):
            nx = nv if k == T - 1 else W[k + 1]; dl = R[k] + C['gam'] * nx * (1 - D[k]) - W[k]; g_ = dl + C['gam'] * C['lam'] * (1 - D[k]) * g_; adv[k] = g_
        O, X, L, W = torch.cat(O), torch.cat(X), torch.cat(L), torch.cat(W); A = adv.reshape(-1); G = A + W; A = (A - A.mean()) / (A.std() + 1e-6); Z = nz(O)
    kls = []
    for _ in range(int(C['ep'])):
        for j in torch.randperm(B * T, device=dev).chunk(int(C['mb'])):
            m = pi(Z[j])[:, :na]; lp = lp_(X[j], m); q = (lp - L[j]).exp(); lpi = -torch.min(q * A[j], q.clamp(1 - C['clip'], 1 + C['clip']) * A[j]).mean(); lv = F.smooth_l1_loss(V(Z[j])[:, 0], G[j]); loss = lpi + lv - C['ent'] * ls.sum() + 1e-3 * m.pow(2).mean()
            opt.zero_grad(set_to_none=True); loss.backward(); nn.utils.clip_grad_norm_([*pi.parameters(), *V.parameters(), ls], 1.0); opt.step(); kls.append(float((L[j] - lp).mean()))
    k = float(np.mean(kls[-int(C['mb']):])); lr = min(max(lr / 1.5 if k > 2 * C['kl'] else lr * 1.5 if k < C['kl'] / 2 else lr, 1e-5), 1e-3)
    for p in opt.param_groups: p['lr'] = lr
    with torch.no_grad(): ls.clamp_(C['lsmin'], 0.0)
    it += 1
