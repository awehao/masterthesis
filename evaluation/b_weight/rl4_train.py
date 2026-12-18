"""後續研究 B rl_4 訓練端（12/18）：分階段速度決策（rl4_phase.py）的 SAC，每趟 3 個決策（grasp／bin／stow）、γ＝1。用 .venv-dl0 跑。

  rl4_train.py <資料夾> --ref ct:TAG,TAG,..;ea:...      由同位置 F 趟（無行人）建參考（T_F、jb_F、ja_F、e_F、各段成本 c_F）寫進 config.json
  rl4_train.py <資料夾> --init                           建初始策略（均值 0 ⇒ 動作 0＝完整 F）
  rl4_train.py <資料夾> --ingest TAG --loc ct [--score 評分 json]   收一趟、做更新、匯出 policy.npz

獎勵與評分同一把尺（scenario_panel／seg_score：J＝T/T_F＋0.15(jb/jb_F＋ja/ja_F)＋0.2 e/e_F）：
  替身實際軌跡（0.01 s、0.25 s 移動平均）逐樣本平方急動 ⇒ 各段占整段平方和的比例；
  段成本 c＝段時間/T_F＋0.15·(底盤占比·jb/jb_F＋手臂占比·ja/ja_F)（各段加上段外＝整段 J 扣閉爪項，精確可加）；
  各決策擁有一段：grasp＝[送取物封包, 抬起確認)、bin＝[抬起確認, 放進盒)、stow＝[放進盒, 收臂完成]；
  r＝−(c − 同位置 F 同段平均 c_F)；grasp 另加 −0.2(e/e_F − 1)；失敗 ⇒ 最後一個決策 −FAIL_PEN。
  段外（交權→送封包）不歸給任何決策（行人造成的接近段差異不混進回報）。"""
import argparse
import json
import math
import os
import sys

import numpy as np
import torch
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sac_train as SAC                                                 # noqa: E402
import seg_score as SS                                                  # noqa: E402

OBS, ACT = 10, 1                                                        # rl4_phase.OBS_DIM／ACT_DIM
SAC.OBS, SAC.ACT = OBS, ACT
PH = ('grasp', 'bin', 'stow')
DEF = dict(hidden=64, lr=3e-4, gamma=1.0, tau=0.01, batch=128, ups_per_ep=40, warmup=24, init_std=0.5, target_entropy=-1.0,
           reward_scale=10.0, init_alpha=0.05, alpha_lr=1e-3, FAIL_PEN=1.5, seed=0, ref={}, D_SAFE=0.30, PEN_SAFE=0.5, PEN_RT=0.2)


def phase_cost(tag, ref=None):
    """一趟的各段成本（ref＝None 時回傳原始量供建參考）。"""
    D = SS.D
    w = json.load(open(os.path.join(D, tag + '_d2w.json')))
    rows = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
    ev = {}
    for e in w['events']:
        ev.setdefault(e['what'] if e['what'] != 'pick_phase' else 'phase:' + str(e.get('phase')), e)
    t0 = ev['d2_takeover']['t']
    t1 = float(ev['seg_end']['t']) if 'seg_end' in ev else float(rows[-1, 0])
    R = rows[(rows[:, 0] >= t0) & (rows[:, 0] <= t1)]
    dt, K = 0.01, SS.SMOOTH_K
    qd = SS._ma(np.diff(R[:, 4:10], axis=0) / dt, K)
    ja2 = ((np.diff(qd, n=2, axis=0) / dt ** 2) ** 2).sum(1)
    ta = R[1 + K // 2 + 1: 1 + K // 2 + 1 + len(ja2), 0]
    th, tw = R[:, 3], R[:, 11:14]
    V = np.c_[np.cos(th) * tw[:, 0] - np.sin(th) * tw[:, 1], np.sin(th) * tw[:, 0] + np.cos(th) * tw[:, 1]]
    jb2 = np.linalg.norm(np.diff(SS._ma(V, K), n=2, axis=0) / dt ** 2, axis=1) ** 2
    tb = R[K // 2 + 1: K // 2 + 1 + len(jb2), 0]
    ja2, jb2 = ja2[:len(ta)], jb2[:len(tb)]
    tk = lambda k: float(ev[k]['t']) if k in ev else None             # noqa: E731
    cuts = dict(out=(t0, tk('pick_app')), grasp=(tk('pick_app'), tk('pick_lifted')), bin=(tk('pick_lifted'), tk('pick_binned')), stow=(tk('pick_binned'), tk('pick_stowed')))
    raw = dict(T=t1 - t0, jb=float(np.sqrt(jb2.mean())), ja=float(np.sqrt(ja2.mean())), seg={})
    for k, (a, b) in cuts.items():
        if a is None or b is None:
            continue
        raw['seg'][k] = dict(dur=b - a, sb=float(jb2[(tb >= a) & (tb < b)].sum() / max(jb2.sum(), 1e-12)), sa=float(ja2[(ta >= a) & (ta < b)].sum() / max(ja2.sum(), 1e-12)))
    if ref is None:
        return raw
    c = {k: v['dur'] / ref['T_F'] + 0.15 * (v['sb'] * raw['jb'] / ref['jb_F'] + v['sa'] * raw['ja'] / ref['ja_F']) for k, v in raw['seg'].items()}
    return dict(raw, c=c)


def build_ref(spec):
    out = {}
    for it in spec.split(';'):
        loc, tags = it.split(':')
        tags = tags.split(',')
        raws = [phase_cost(t) for t in tags]
        eps = []
        for t in tags:
            sc = SS.score(t)
            if sc.get('close_ep_mm') is not None:
                eps.append(float(sc['close_ep_mm']))
        r = dict(T_F=float(np.mean([x['T'] for x in raws])), jb_F=float(np.mean([x['jb'] for x in raws])), ja_F=float(np.mean([x['ja'] for x in raws])),
                 e_F=float(np.mean(eps)) if eps else 8.5, tags=tags)
        cs = [phase_cost(t, r)['c'] for t in tags]
        r['c_F'] = {k: float(np.mean([c[k] for c in cs if k in c])) for k in ('out',) + PH}
        out[loc] = r
    return out


def load_dec(d, tag):
    L = []
    for f in sorted(os.listdir(os.path.join(d, 'logs'))):
        if f.startswith(tag + '.') and f.endswith('.jsonl'):
            L += [json.loads(l_) for l_ in open(os.path.join(d, 'logs', f)) if l_.strip()]
    L.sort(key=lambda x: x['w'])
    seen, out = set(), []
    for x in L:
        if x['ph'] not in seen:
            seen.add(x['ph'])
            out.append(x)
    return out


def rewards(L, tag, sc, ref, cf):
    r = np.zeros(len(L))
    pc = None
    try:
        pc = phase_cost(tag, ref)
    except Exception:                                                 # noqa: BLE001
        pass
    for i, x in enumerate(L):
        if pc is not None and x['ph'] in pc['c']:
            r[i] = -(pc['c'][x['ph']] - ref['c_F'][x['ph']])
            if x['ph'] == 'grasp' and sc.get('close_ep_mm') is not None:
                r[i] -= 0.2 * (float(sc['close_ep_mm']) / ref['e_F'] - 1.0)
    if not sc.get('ok'):
        r[-1] -= cf['FAIL_PEN']
    if sc.get('walker_dmin') is not None and float(sc['walker_dmin']) < cf['D_SAFE']:   # 12/18 第二階段：與評分同式的行人淨空與即時性扣分（放最後一個決策；γ＝1 前面的決策都看得到）
        r[-1] -= cf['PEN_SAFE']
    tk = sc.get('ticks') or {}
    if tk.get('n'):
        r[-1] -= cf['PEN_RT'] * 100.0 * float(tk['over50']) / float(tk['n'])
    return r, pc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--ingest')
    ap.add_argument('--loc')
    ap.add_argument('--score')
    ap.add_argument('--ref')
    ap.add_argument('--init', action='store_true')
    ap.add_argument('--updates', type=int)
    a = ap.parse_args()
    d = a.dir
    os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
    cfp = os.path.join(d, 'config.json')
    cf0 = json.load(open(cfp)) if os.path.exists(cfp) else {}
    cf = dict(DEF, **cf0)
    if a.ref:
        cf0['ref'] = dict(cf0.get('ref', {}), **build_ref(a.ref))
        json.dump(cf0, open(cfp, 'w'), ensure_ascii=False, indent=1)
        print(json.dumps({k: dict(T_F=round(v['T_F'], 3), jb_F=round(v['jb_F'], 3), ja_F=round(v['ja_F'], 3), e_F=round(v['e_F'], 2), c_F={p: round(c, 4) for p, c in v['c_F'].items()}) for k, v in cf0['ref'].items()}, ensure_ascii=False))
        return
    torch.set_num_threads(1)
    torch.manual_seed(int(cf['seed']))
    h = int(cf['hidden'])
    actor, critic, critic_t = SAC.Actor(h), SAC.Critic(h), SAC.Critic(h)
    log_alpha = torch.full((1,), math.log(cf['init_alpha']), requires_grad=True)
    oa, oc, oal = torch.optim.Adam(actor.parameters(), cf['lr']), torch.optim.Adam(critic.parameters(), cf['lr']), torch.optim.Adam([log_alpha], cf['alpha_lr'])
    ck = os.path.join(d, 'ckpt.pt')
    st = dict(version=0, n_updates=0, episodes=[])
    if os.path.exists(ck):
        C = torch.load(ck, weights_only=False)
        actor.load_state_dict(C['actor']); critic.load_state_dict(C['critic']); critic_t.load_state_dict(C['critic_t'])
        oa.load_state_dict(C['oa']); oc.load_state_dict(C['oc']); oal.load_state_dict(C['oal'])
        log_alpha.data[:] = C['log_alpha']; st = C['st']
    else:
        with torch.no_grad():
            actor.mu.weight.zero_(); actor.mu.bias.zero_(); actor.ls.weight.zero_(); actor.ls.bias.fill_(math.log(cf['init_std']))
        critic_t.load_state_dict(critic.state_dict())
    buf = SAC.Buffer(os.path.join(d, 'buffer.npz'))
    info = {}
    if a.ingest:
        L = load_dec(d, a.ingest)
        sc = json.load(open(a.score)) if a.score else dict(ok=False)
        ref = cf['ref'][a.loc]
        if L:
            r, pc = rewards(L, a.ingest, sc, ref, cf)
            S = np.array([x['s'] for x in L]); A = np.array([x['a'] for x in L])
            S2 = np.r_[S[1:], S[-1:]]
            done = np.zeros(len(L)); done[-1] = 1.0
            buf.add(S, A, r * cf['reward_scale'], S2, done, np.full(len(L), len(st['episodes'])))
            buf.save()
            info = dict(tag=a.ingest, loc=a.loc, ok=bool(sc.get('ok')), T=sc.get('T_seg'), pol=L[0].get('pol'), ph=[x['ph'] for x in L], f=[x['f'] for x in L],
                        r=[round(float(v), 4) for v in r], ret=round(float(r.sum()), 4),
                        dJ_out=None if pc is None or 'out' not in pc['c'] else round(pc['c']['out'] - ref['c_F']['out'], 4))
        else:
            info = dict(tag=a.ingest, loc=a.loc, skipped='no_decisions', ok=bool(sc.get('ok')))
        st['episodes'].append(info)
    nup = a.updates if a.updates is not None else (int(cf['ups_per_ep']) if (a.ingest and 'skipped' not in info and len(buf) >= cf['warmup']) else 0)
    D_ = {k: torch.as_tensor(v, dtype=torch.float32) for k, v in buf.d.items() if k != 'ep'} if len(buf) else {}
    lq, al = [], []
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
        lq.append(float(loss_q.detach())); al.append(float(log_alpha.detach().exp()))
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
    out = dict(info, buffer=len(buf), updates=nup, version=st['version'], loss_q=round(float(np.mean(lq)), 5) if lq else None, alpha=round(al[-1], 4) if al else None)
    with open(os.path.join(d, 'train_log.jsonl'), 'a') as f:
        f.write(json.dumps(out) + '\n')
    print(json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
