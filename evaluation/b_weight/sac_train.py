"""後續研究 B：SAC 訓練端（12/15 Howard 同意 SAC）。用 .venv-dl0（有 torch）跑；控制器那端只用 numpy 前向（rl_actor.Policy）。

每趟替身結束後呼叫一次：
  .venv-dl0/bin/python evaluation/b_weight/sac_train.py <訓練資料夾> --ingest <TAG> [--score <seg_score json>] [--updates-per-step 2]
  1. 讀 <資料夾>/logs/<TAG>.*.jsonl（rl_actor 逐決策記錄；取決策數最多的程序檔）與段落評分 ⇒ 轉移 (s, a, r, s', done) 存進回放緩衝 buffer.npz。
  2. 做 SAC 更新（雙 Q、目標網路軟更新、熵係數自動調整、tanh 壓縮高斯）。
  3. 匯出 policy.npz（numpy 前向用：W0,b0,W1,b1,Wm,bm,Ws,bs,version）與 ckpt.pt（可接續）。
獎勵（與搜尋的目標函數同一把尺，見 reward()）：每個決策區間 −(區間時間／T_REF)·(1＋λs·平順比)；最後一步再加 −λe·閉爪誤差比、失敗 −FAIL、
離行人 < D_SAFE −PEN_SAFE、慢拍比例 −PEN_RT·%。平順比用區間內底盤／手臂命令速度二次差的 RMS ÷ 參考值（config 的 jb_ref／ja_ref；
先跑幾趟動作 0 的基準趟用 --calib 估）。
--init：只建初始策略（均值頭為 0 ⇒ 動作 0＝基準倍率；標準差 RL_EXPLORE_STD）。"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

OBS, ACT = 22, 4
DEF = dict(hidden=256, lr=3e-4, gamma=0.99, tau=0.005, batch=256, ups=2.0, warmup=300, init_std=0.5, target_entropy=-float(ACT),
           T_REF=35.0, DT=0.05, lam_s=0.3, lam_e=0.2, FAIL=3.0, D_SAFE=0.30, PEN_SAFE=0.5, PEN_RT=0.2, jb_ref=None, ja_ref=None, ep_ref=8.5, seed=0,
           reward_scale=20.0, init_alpha=0.05, alpha_lr=1e-3)                # 每步獎勵約 −0.02 ⇒ 放大 20 倍；熵係數從 0.05 起（從 1 起會讓熵項壓過獎勵好幾千次更新）


def mlp(i, o, h):
    return nn.Sequential(nn.Linear(i, h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, o))


class Actor(nn.Module):
    def __init__(self, h):
        super().__init__()
        self.l0, self.l1 = nn.Linear(OBS, h), nn.Linear(h, h)
        self.mu, self.ls = nn.Linear(h, ACT), nn.Linear(h, ACT)

    def forward(self, s):
        x = F.relu(self.l1(F.relu(self.l0(s))))
        return self.mu(x), torch.clamp(self.ls(x), -5.0, 1.0)

    def sample(self, s):
        mu, ls = self(s)
        std = ls.exp()
        u = mu + std * torch.randn_like(mu)
        a = torch.tanh(u)
        lp = (-0.5 * ((u - mu) / std) ** 2 - ls - 0.5 * math.log(2 * math.pi)).sum(-1) - torch.log(1 - a ** 2 + 1e-6).sum(-1)
        return a, lp

    def export(self, path, version):
        d = {k: v.detach().cpu().numpy().astype(np.float64) for k, v in (('W0', self.l0.weight), ('b0', self.l0.bias), ('W1', self.l1.weight), ('b1', self.l1.bias),
                                                                          ('Wm', self.mu.weight), ('bm', self.mu.bias), ('Ws', self.ls.weight), ('bs', self.ls.bias))}
        tmp = path + '.tmp.npz'
        np.savez(tmp, version=np.array(version), **d)
        os.replace(tmp, path)


class Critic(nn.Module):
    def __init__(self, h):
        super().__init__()
        self.q1, self.q2 = mlp(OBS + ACT, 1, h), mlp(OBS + ACT, 1, h)

    def forward(self, s, a):
        x = torch.cat([s, a], -1)
        return self.q1(x).squeeze(-1), self.q2(x).squeeze(-1)


def load_log(d, tag):
    fs = glob.glob(os.path.join(d, 'logs', tag + '.*.jsonl'))
    best = []
    for f in fs:
        L = [json.loads(l_) for l_ in open(f) if l_.strip()]
        if len(L) > len(best):
            best = L
    return [x for x in best if not x.get('end')]


def reward(L, sc, cf):
    """L：決策記錄（依序）；sc：seg_score 結果。回每個轉移的獎勵（長度 len(L)）與分項。
    區間 i（決策 i 之後到決策 i+1 之前）的原始量在 L[i+1]['prev']；最後一個區間沒有記錄（工作程序結束時被收掉）⇒ 用前一區間的平順比。"""
    n = len(L)
    r, parts = np.zeros(n), []
    jbr, jar = float(cf['jb_ref'] or 1.0), float(cf['ja_ref'] or 1.0)
    last_sm = 1.0
    for i in range(n):
        pv = L[i + 1]['prev'] if i + 1 < n else None
        if pv is not None and pv['n'] > 0:
            dt = pv['n'] * cf['DT']
            sm = 0.5 * (math.sqrt(pv['jb'] / pv['n']) / jbr + math.sqrt(pv['ja'] / pv['n']) / jar)
            last_sm = sm
        else:
            dt, sm = (L[i]['n'] - L[i - 1]['n']) * cf['DT'] if i > 0 else 0.5, last_sm
        r[i] = -(dt / cf['T_REF']) * (1.0 + cf['lam_s'] * sm)
        parts.append(dict(dt=round(dt, 3), sm=round(sm, 4)))
    if cf.get('sm_form') == 'avg' and parts:                          # 12/17 與評估 J 對齊：J＝時間比＋λ·平均平順比（平順懲罰不因跑得快而變小）
        T_ep = max(sum(p_['dt'] for p_ in parts), 1e-6)              # ⇒ 每步 −dt/T_REF − λ·sm·dt/T_ep；總和＝T/T_REF＋λ·時間加權平均平順比
        for i, p_ in enumerate(parts):                                # 原式 −dt/T_REF·(1＋λ·sm) 的平順總懲罰＝λ·sm·T/T_REF，越快越小 ⇒ 偏快
            r[i] = -(p_['dt'] / cf['T_REF']) - cf['lam_s'] * p_['sm'] * p_['dt'] / T_ep
    term = 0.0
    ok = bool(sc.get('ok'))
    if not ok:
        term -= cf['FAIL']
    else:
        if sc.get('close_ep_mm') is not None:
            term -= cf['lam_e'] * float(sc['close_ep_mm']) / cf['ep_ref']
        if sc.get('walker_dmin') is not None and float(sc['walker_dmin']) < cf['D_SAFE']:
            term -= cf['PEN_SAFE']
        tk = sc.get('ticks') or {}
        if tk.get('n'):
            term -= cf['PEN_RT'] * 100.0 * float(tk['over50']) / float(tk['n'])
    if n:
        r[-1] += term
    return r, parts, term


class Buffer:
    def __init__(self, path):
        self.path = path
        if os.path.exists(path):
            z = np.load(path)
            self.d = {k: z[k] for k in z.files}
        else:
            self.d = dict(s=np.zeros((0, OBS)), a=np.zeros((0, ACT)), r=np.zeros(0), s2=np.zeros((0, OBS)), done=np.zeros(0), ep=np.zeros(0, int))

    def add(self, s, a, r, s2, done, ep):
        for k, v in (('s', s), ('a', a), ('r', r), ('s2', s2), ('done', done), ('ep', ep)):
            self.d[k] = np.concatenate([self.d[k], np.asarray(v, self.d[k].dtype)])

    def save(self):
        tmp = self.path + '.tmp.npz'
        np.savez(tmp, **self.d)
        os.replace(tmp, self.path)

    def __len__(self):
        return len(self.d['r'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--ingest', default=None)
    ap.add_argument('--score', default=None)
    ap.add_argument('--init', action='store_true')
    ap.add_argument('--updates', type=int, default=None)
    a = ap.parse_args()
    d = a.dir
    os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
    cfp = os.path.join(d, 'config.json')
    cf = dict(DEF, **(json.load(open(cfp)) if os.path.exists(cfp) else {}))
    global OBS, ACT
    if str((cf.get('extra_env') or {}).get('RL_SPEED', '0')) == '1':  # 12/16 RL 學權重＋車速：動作 6 維（4 權重＋底盤／手臂速度比例）、狀態 31 維（rl_actor 同式）
        OBS, ACT = 31, 6
        if not os.path.exists(cfp) or 'target_entropy' not in json.load(open(cfp)):
            cf['target_entropy'] = -float(ACT)
    torch.set_num_threads(2)
    torch.manual_seed(int(cf['seed']))
    h = int(cf['hidden'])
    actor, critic, critic_t = Actor(h), Critic(h), Critic(h)
    log_alpha = torch.zeros(1, requires_grad=True)
    with torch.no_grad():
        log_alpha.fill_(math.log(cf['init_alpha']))
    oa, oc, oal = torch.optim.Adam(actor.parameters(), cf['lr']), torch.optim.Adam(critic.parameters(), cf['lr']), torch.optim.Adam([log_alpha], cf['alpha_lr'])
    ck = os.path.join(d, 'ckpt.pt')
    st = dict(version=0, n_updates=0, episodes=[])
    if os.path.exists(ck):
        C = torch.load(ck, weights_only=False)
        actor.load_state_dict(C['actor']); critic.load_state_dict(C['critic']); critic_t.load_state_dict(C['critic_t'])
        oa.load_state_dict(C['oa']); oc.load_state_dict(C['oc']); oal.load_state_dict(C['oal'])
        log_alpha.data[:] = C['log_alpha']; st = C['st']
    else:
        with torch.no_grad():                                         # 初始：均值 0（＝基準倍率）、標準差 init_std
            actor.mu.weight.zero_(); actor.mu.bias.zero_(); actor.ls.weight.zero_(); actor.ls.bias.fill_(math.log(cf['init_std']))
        critic_t.load_state_dict(critic.state_dict())
    buf = Buffer(os.path.join(d, 'buffer.npz'))
    info = dict()
    if a.ingest:
        L = load_log(d, a.ingest)
        sc = json.load(open(a.score)) if a.score else dict(ok=False)
        if len(L) >= 2:
            r, parts, term = reward(L, sc, cf)
            S = np.array([x['s'] for x in L]); A = np.array([x['a'] for x in L])
            S2 = np.r_[S[1:], S[-1:]]
            done = np.zeros(len(L)); done[-1] = 1.0
            ep = len(st['episodes'])
            buf.add(S, A, r * cf['reward_scale'], S2, done, np.full(len(L), ep))
            buf.save()
            info = dict(tag=a.ingest, n_dec=len(L), ret=round(float(r.sum()), 4), term=round(term, 4), ok=bool(sc.get('ok')), T=sc.get('T_seg'), pol=L[0].get('pol'),
                        sm_mean=round(float(np.mean([p['sm'] for p in parts])), 4))
            st['episodes'].append(info)
        else:
            info = dict(tag=a.ingest, n_dec=len(L), skipped='too_few_decisions')
            st['episodes'].append(info)
    n_new = info.get('n_dec', 0) if 'skipped' not in info else 0
    nup = a.updates if a.updates is not None else (int(cf['ups'] * n_new) if len(buf) >= cf['warmup'] else 0)
    D_ = {k: torch.as_tensor(v, dtype=torch.float32) for k, v in buf.d.items() if k != 'ep'}
    lq, lpi, al = [], [], []
    for _ in range(nup):
        idx = torch.randint(0, len(buf), (min(int(cf['batch']), len(buf)),))
        s, act, r_, s2, dn = D_['s'][idx], D_['a'][idx], D_['r'][idx], D_['s2'][idx], D_['done'][idx]
        alpha = log_alpha.exp().detach()
        with torch.no_grad():
            a2, lp2 = actor.sample(s2)
            q1t, q2t = critic_t(s2, a2)
            y = r_ + cf['gamma'] * (1 - dn) * (torch.min(q1t, q2t) - alpha * lp2)
        q1, q2 = critic(s, act)
        loss_q = F.mse_loss(q1, y) + F.mse_loss(q2, y)
        oc.zero_grad(); loss_q.backward(); oc.step()
        an, lp = actor.sample(s)
        q1n, q2n = critic(s, an)
        loss_pi = (alpha * lp - torch.min(q1n, q2n)).mean()
        oa.zero_grad(); loss_pi.backward(); oa.step()
        loss_a = -(log_alpha * (lp.detach() + cf['target_entropy'])).mean()
        oal.zero_grad(); loss_a.backward(); oal.step()
        with torch.no_grad():
            for p, pt in zip(critic.parameters(), critic_t.parameters()):
                pt.mul_(1 - cf['tau']).add_(cf['tau'] * p)
        lq.append(float(loss_q.detach())); lpi.append(float(loss_pi.detach())); al.append(float(log_alpha.detach().exp()))
    st['n_updates'] += nup
    if nup or a.init or not os.path.exists(os.path.join(d, 'policy.npz')):
        st['version'] += 1 if nup else 0
        actor.export(os.path.join(d, 'policy.npz'), st['version'])
        if nup:
            os.makedirs(os.path.join(d, 'policies'), exist_ok=True)
            actor.export(os.path.join(d, 'policies', 'policy_v%04d.npz' % st['version']), st['version'])
    torch.save(dict(actor=actor.state_dict(), critic=critic.state_dict(), critic_t=critic_t.state_dict(), oa=oa.state_dict(), oc=oc.state_dict(), oal=oal.state_dict(),
                    log_alpha=log_alpha.detach().clone(), st=st), ck + '.tmp')
    os.replace(ck + '.tmp', ck)
    out = dict(info, buffer=len(buf), updates=nup, version=st['version'], loss_q=round(float(np.mean(lq)), 5) if lq else None, loss_pi=round(float(np.mean(lpi)), 5) if lpi else None,
               alpha=round(al[-1], 4) if al else None)
    with open(os.path.join(d, 'train_log.jsonl'), 'a') as f:
        f.write(json.dumps(out) + '\n')
    print(json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
