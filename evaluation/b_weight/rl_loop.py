"""後續研究 B：SAC 訓練迴圈（12/15 Howard 同意 SAC）。系統 Python 跑；訓練端用 .venv-dl0（sac_train.py）。

用法：rl_loop.py <訓練資料夾> [--episodes N]
資料夾內 config.json（第一次寫預設，可先改再跑；sac_train.py 也讀同一檔的 SAC／獎勵設定）：
  base       RL_BASE（實際倍率；'drive=kq,kb,ka,kw;reach=…;carry=…'）——動作 0＝這組
  train_seeds／walker_t0_range：訓練情境（圓柱種子、行人時間偏移均勻抽）
  eval_ctx、eval_every：每 eval_every 趟插一趟確定性評估（RL_DET=1），固定情境輪流
  n_calib：開頭幾趟動作 0（RL_DET=1、沒有策略檔）⇒ 估 jb_ref／ja_ref（平順參考）、T_REF、ep_ref 寫回 config
  extra_env：其他環境變數（例如加速用的 D2_RTF、期限、D2_LATE_RECOVER）
每趟：run_seg.sh（RL_POLICY＝資料夾/policy.npz、RL_LOG＝資料夾/logs/<TAG>）⇒ seg_score ⇒ sac_train.py --ingest ⇒ episodes.jsonl。可中斷後同指令接續。"""
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from search_fixed import run_seg as _run_seg_old                       # noqa: E402


def run_seg(tag, env):
    """12/16：改用 scenario_panel.run_one（起跑前等乾淨、牆鐘上限收掉、收尾確認；舊 run_seg 等不到就放棄 ⇒ 下一趟被 wait_clean 擋下）。"""
    import scenario_panel as SPN
    return SPN.run_one(tag, env)


def pick_ctx(cf, rng):
    """訓練／校準情境：config 有 train_ctx（12/16 放置位置＋行人）就從清單抽，'_t0'＝行人時間偏移範圍；沒有＝原本（茶几種子＋偏移範圍）。"""
    if cf.get('train_ctx'):
        c = dict(cf['train_ctx'][int(rng.integers(len(cf['train_ctx'])))])
        t0 = c.pop('_t0', None)
        if t0:
            c['D2_WALKER_T0'] = round(float(rng.uniform(*t0)), 1)
        return c
    return dict(CYL_SEED=int(rng.choice(cf['train_seeds'])), D2_WALKER_T0=round(float(rng.uniform(*cf['walker_t0_range'])), 1))

ROOT = os.path.dirname(os.path.dirname(HERE))
VPY = os.path.join(ROOT, '.venv-dl0', 'bin', 'python')
DEFAULT = dict(base='drive=1,1,1,1;reach=1,1,1,1;carry=1,1,1,1', train_seeds=[1, 3, 6, 7, 8], walker_t0_range=[35.0, 80.0],
               eval_ctx=[dict(CYL_SEED=4, D2_WALKER_T0=50), dict(CYL_SEED=5, D2_WALKER_T0=66), dict(CYL_SEED=2, D2_WALKER_T0=62)], eval_every=10,
               n_calib=3, extra_env={}, tag_prefix='rl1', rl_every=10, seed=20261215)


def train_step(d, tag, score_path):
    r = subprocess.run([VPY, os.path.join(HERE, 'sac_train.py'), d, '--ingest', tag, '--score', score_path], capture_output=True, text=True,
                       env={k: v for k, v in os.environ.items() if k != 'VIRTUAL_ENV'})
    out = (r.stdout or '').strip().splitlines()
    try:
        return json.loads(out[-1])
    except Exception:                                                 # noqa: BLE001
        return dict(error=(r.stderr or r.stdout)[-800:])


def calib(d, cf, tags):
    """動作 0 趟的平順／時間／閉爪參考 ⇒ 寫回 config。"""
    jb, ja, n, T, ep = 0.0, 0.0, 0, [], []
    for t in tags:
        for f in [os.path.join(d, 'logs', x) for x in os.listdir(os.path.join(d, 'logs')) if x.startswith(t + '.')]:
            L = [json.loads(l_) for l_ in open(f) if l_.strip()]
            for x in L[1:]:
                jb += x['prev']['jb']; ja += x['prev']['ja']; n += x['prev']['n']
        sc = json.load(open(os.path.join(d, 'scores', t + '.json')))
        if sc.get('ok'):
            T.append(float(sc['T_seg']))
            if sc.get('close_ep_mm') is not None:
                ep.append(float(sc['close_ep_mm']))
    if n == 0 or not T:
        return None
    upd = dict(jb_ref=math.sqrt(jb / n), ja_ref=math.sqrt(ja / n), T_REF=float(np.mean(T)), ep_ref=float(np.mean(ep)) if ep else 8.5, calib_tags=tags)
    cf.update(upd)
    json.dump(cf, open(os.path.join(d, 'config.json'), 'w'), ensure_ascii=False, indent=1)
    return upd


def main():
    d = os.path.abspath(sys.argv[1])
    n_ep = int(sys.argv[sys.argv.index('--episodes') + 1]) if '--episodes' in sys.argv else 400
    for s_ in ('logs', 'scores'):
        os.makedirs(os.path.join(d, s_), exist_ok=True)
    cfp = os.path.join(d, 'config.json')
    if not os.path.exists(cfp):
        json.dump(DEFAULT, open(cfp, 'w'), ensure_ascii=False, indent=1)
    cf = dict(DEFAULT, **json.load(open(cfp)))
    epf = os.path.join(d, 'episodes.jsonl')
    done = [json.loads(l_) for l_ in open(epf)] if os.path.exists(epf) else []
    rng = np.random.default_rng(int(cf['seed']) + len(done))
    k = len(done)
    while k < n_ep:
        tag = '%s_e%04d' % (cf['tag_prefix'], k)
        if k < cf['n_calib']:
            kind, cx = 'calib', (pick_ctx(cf, rng) if cf.get('train_ctx') else dict(CYL_SEED=int(cf['train_seeds'][k % len(cf['train_seeds'])]), D2_WALKER_T0=round(float(rng.uniform(*cf['walker_t0_range'])), 1)))
        elif cf['eval_every'] and (k - cf['n_calib']) % cf['eval_every'] == cf['eval_every'] - 1:
            kind = 'eval'
            cx = dict(cf['eval_ctx'][((k - cf['n_calib']) // cf['eval_every']) % len(cf['eval_ctx'])])
        else:
            kind, cx = 'train', pick_ctx(cf, rng)
        env = dict(cx, RL_LOG=os.path.join(d, 'logs', tag), RL_BASE=cf['base'], RL_SEED=str(int(cf['seed']) + k), RL_EVERY=str(cf['rl_every']), B_W_ONCE='1', **cf['extra_env'])
        env['RL_POLICY'] = os.path.join(d, 'policy.npz') if kind != 'calib' else os.path.join(d, 'no_policy.npz')
        if kind in ('calib', 'eval'):
            env['RL_DET'] = '1'
        sc = run_seg(tag, env)
        sp = os.path.join(d, 'scores', tag + '.json')
        json.dump(sc, open(sp, 'w'), ensure_ascii=False, indent=1, default=str)
        if k == cf['n_calib'] - 1:                                    # 校準趟跑完 ⇒ 參考值寫回 config、建初始策略、把校準趟收進緩衝
            cal = calib(d, cf, ['%s_e%04d' % (cf['tag_prefix'], i) for i in range(cf['n_calib'])])
            print('calib', cal, flush=True)
            subprocess.run([VPY, os.path.join(HERE, 'sac_train.py'), d, '--init'], capture_output=True)
            for i in range(cf['n_calib']):
                t_ = '%s_e%04d' % (cf['tag_prefix'], i)
                train_step(d, t_, os.path.join(d, 'scores', t_ + '.json'))
            tr = dict(note='calib_ingested')
        elif k >= cf['n_calib']:
            tr = train_step(d, tag, sp)
        else:
            tr = dict(note='calib_pending')
        rec = dict(k=k, tag=sc.get('tag', tag), kind=kind, ctx=cx, ok=sc.get('ok'), T=sc.get('T_seg'), why=sc.get('why'), jb=sc.get('jerk_base_rms'), ja=sc.get('jerk_arm_rms'),
                   ep=sc.get('close_ep_mm'), wd=sc.get('walker_dmin'), late=sc.get('late'), train=tr)
        with open(epf, 'a') as f:
            f.write(json.dumps(rec, default=str) + '\n')
        print('%s %s ok=%s T=%s ret=%s v=%s' % (tag, kind, rec['ok'], rec['T'], tr.get('ret'), tr.get('version')), flush=True)
        k += 1


if __name__ == '__main__':
    main()
