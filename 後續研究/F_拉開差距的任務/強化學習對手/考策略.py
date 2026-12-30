#!/usr/bin/env python3
"""把學好的策略放進「一切完美」和「有誤差、有延遲」兩種環境各考一次。用法：考策略.py <策略.pt> <abs|nav> [每種幾段]"""
import os, sys
import torch, torch.nn as nn
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); torch.set_num_threads(int(os.environ.get('OMP_NUM_THREADS', '1')))
from 環境 import Env
p, mode, B = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 512
s = torch.load(p, map_location='cpu', weights_only=True); h = s['0.weight'].shape[0]
for dr in (0, 1):
    ev = Env(H + '/軌跡.npz', H + '/鏈.npz', B, 'cpu', 999, mode=mode, dr=dr); pi = nn.Sequential(nn.Linear(ev.nobs, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, 6)); pi.load_state_dict(s)
    with torch.no_grad():
        ev.reset(torch.ones(B, dtype=torch.bool)); o = ev.obs(); live = torch.ones(B, dtype=torch.bool); dead = torch.zeros_like(live); fin, fb = torch.full((B,), 9.), torch.full((B,), 9.); du = torch.zeros(3); n = ep = ja = 0.; f = [0, 0]
        for _ in range(int(ev.n.max())):
            r, d, e, I = ev.step(torch.tanh(pi(o)[:, :3])); o = ev.obs(); du += (I['du'].pow(2) * live[:, None]).sum(0); n += int(live.sum()); ep += float((I['ep'] * live).sum()); ja += float((I['ja'].pow(2).mean(-1) * live).sum())
            w = live & (ev.n[ev.c] - ev.S['k'] <= 15); f[0] += int((w & (I['ep'] < .004)).sum()); f[1] += int(w.sum()); dead |= d & live; m = e & live; fin[m] = I['ep'][m]; fb[m] = I['db'][m]; live &= ~(d | e)
            if not live.any(): break
    print(mode, '有誤差有延遲' if dr else '一切完美    ', '做到 %.0f%%  手差平均 %.1f mm  最後 0.75 秒手差 4 mm 內 %.0f%%  手臂抖 %.4f  底盤每拍跳 %s' % (100 * float((~dead & (fin < .01) & (fb < .05)).float().mean()), 1e3 * ep / n, 100 * f[0] / f[1], ja / n, [round(float(v), 3) for v in (du / n).sqrt()]), flush=True)
