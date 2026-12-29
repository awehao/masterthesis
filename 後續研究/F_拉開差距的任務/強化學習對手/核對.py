#!/usr/bin/env python3
"""環境核對：① 手臂運動鏈跟控制器用的一樣；② 不學、底盤直接追參考時跟得多準（下限參考）；③ 底盤不動時會怎樣；④ 一步要多久。"""
import sys, time, torch, numpy as np
from 環境 import *
dev = 'cuda'; z = np.load('鏈.npz'); ch = Chain('鏈.npz', dev); R, p, J = ch.fk(torch.tensor(z['q'], dtype=torch.float32, device=dev))
print('位置差最大 %.1e m，轉動差 %.1e，Jacobian 差 %.1e' % (abs(p.cpu().numpy() - z['T'][:, :3, 3]).max(), abs(R.cpu().numpy() - z['T'][:, :3, :3]).max(), abs(J.cpu().numpy() - z['J']).max()))
def servo(e):
    q = e.S['q']; T1 = e.ref(1)[1]; T0 = e.ref(0)[1]; d = (T1[:, :3] - T0[:, :3]); d[:, 2] = wrap(d[:, 2]); er = T0[:, :3] - q[:, :3]; er[:, 2] = wrap(er[:, 2]); v = d / DT + 1.5 * er
    c, s = torch.cos(q[:, 2]), torch.sin(q[:, 2]); u = torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]], -1); return torch.where(u >= 0, u / e.hi, -u / e.lo).clamp(-1, 1)
for nm, f in (('底盤追參考', servo), ('底盤不動', lambda e: torch.zeros(e.B, 3, device=dev))):
    e = Env('軌跡.npz', '鏈.npz', 1024, dev, 999); o = e.obs(); live = torch.ones(e.B, dtype=torch.bool, device=dev); hit = ~live; dead = ~live; fin = torch.full((e.B,), 9., device=dev); ret = 0; n = 0; ja = 0; E_ = 0; fb = fin.clone(); t0 = time.time(); ks = 0
    for _ in range(int(e.n.max())):
        r, d, en, I = e.step(f(e)); e.obs(); ks += 1; ret += r * live; n += live.sum(); ja += (I['ja'].pow(2).mean(-1) * live).sum(); E_ += (I['ep'] * live).sum(); hit |= I['hit'] & live; dead |= d & live; m = en & live; fin[m] = I['ep'][m]; fb[m] = I['db'][m]; live &= ~(d | en)
    ok = ~dead & (fin < .01) & (fb < .05); print(nm, '總分 %.1f' % ret.mean(), '做到 %.3f' % ok.float().mean(), '撞 %.3f' % hit.float().mean(), '跟丟 %.3f' % (dead & ~hit).float().mean(), '平均差 %.1f mm' % (1e3 * E_ / n), '結束差中位 %.1f mm' % (1e3 * fin[~dead].median()), '急動 %.2f' % ((ja / n).sqrt() / DT ** 2), '一步 %.1f ms（%d 個一起）' % ((time.time() - t0) / ks * 1e3, e.B))
    print('   各段做到：', {k: round(float(ok[torch.tensor(e.name == k, device=dev)[e.c]].float().mean()), 2) for k in dict.fromkeys(e.name)})
print('觀測', e.nobs)
