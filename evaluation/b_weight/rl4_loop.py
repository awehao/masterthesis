"""後續研究 B rl_4 訓練迴圈（12/18）：分階段速度決策（rl4_phase.py＋rl4_train.py）。系統 Python 跑；訓練端用 .venv-dl0。
用法：rl4_loop.py <訓練資料夾> [--episodes N]
config.json（rl4_train.py --ref 先寫好同位置 F 參考）另可設：
  train_ctx  訓練位置（scenario_panel.PLACE_SCEN 的鍵；12/18 審查：預設 ct／ea，邊桌 B 保留當沒看過的位置；課程第一階段無行人）
  eval_ctx   評估位置（輪流；預設 ct／ea／eb）。評估趟只記錄、不進緩衝、不更新（12/18 審查：評估資料不混進訓練）
  zero_first 開頭幾輪「RL4-zero」（RL4_DET＝1、無策略檔 ⇒ 動作 0）：新版選位（PICK_V_AUTO）＋速度＝F，分開「選位的差異」與「RL 的效果」；不進訓練
  extra_ctx  其他情境（dict：鍵→env，例如行人；loc 指向參考用的位置）
  eval_every 每幾趟插一趟確定性評估（RL4_DET=1，位置輪流）
  range      RL4_RANGE（預設 grasp=0.75,1.5;bin=0.75,1.5;stow=0.75,2.0）
每趟：scenario_panel.run_one（B_W＝F、RL4=1、PICK_V_AUTO=1）⇒ rl4_train.py --ingest ⇒ episodes.jsonl。可中斷後同指令接續。"""
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.dirname(os.path.dirname(HERE))
VPY = os.path.join(ROOT, '.venv-dl0', 'bin', 'python')
F_W = '0.3934,1.6847,5.0,3.1434'
DEFAULT = dict(train_ctx=['ct', 'ea'], eval_ctx=['ct', 'ea', 'eb'], zero_first=1, extra_ctx={}, eval_every=10, range='grasp=0.75,1.5;bin=0.75,1.5;stow=0.75,2.0', tag_prefix='rl4', seed=20261218,
               extra_env={})


def reap_mask():
    """qpfail 路徑留下的 door_leaf_scan_mask 孤兒（被 systemd --user 收養、重複發 /scan_shield）。"""
    try:
        out = subprocess.run(['ps', '-eo', 'pid=,ppid=,etimes=,comm=,args='], capture_output=True, text=True).stdout
        sysd = subprocess.run(['pgrep', '-u', str(os.getuid()), '-x', 'systemd'], capture_output=True, text=True).stdout.split()
        for l_ in out.splitlines():
            p = l_.split(None, 4)
            if len(p) == 5 and p[3].startswith('python') and p[1] in sysd and int(p[2]) > 30 and 'door_leaf_scan_mask' in p[4]:
                os.kill(int(p[0]), 15)
    except Exception:                                                 # noqa: BLE001
        pass


def ctx_env(cf, key):
    import scenario_panel as SPN
    if key in cf['extra_ctx']:
        c = dict(cf['extra_ctx'][key])
        t0 = c.pop('_t0', None)                                       # 12/18 第二階段：行人時間偏移均勻抽（[lo, hi]）
        if t0:
            c['D2_WALKER_T0'] = round(float(np.random.default_rng().uniform(*t0)), 1)
        return c.pop('loc'), {k: str(v) for k, v in c.items()}
    return key, {k: str(v) for k, v in SPN.PLACE_SCEN[key]['env'].items()}


def train_step(d, tag, loc, score_path):
    r = subprocess.run([VPY, os.path.join(HERE, 'rl4_train.py'), d, '--ingest', tag, '--loc', loc, '--score', score_path], capture_output=True, text=True,
                       env={k: v for k, v in os.environ.items() if k != 'VIRTUAL_ENV'})
    out = (r.stdout or '').strip().splitlines()
    try:
        return json.loads(out[-1])
    except Exception:                                                 # noqa: BLE001
        return dict(error=(r.stderr or r.stdout)[-800:])


def main():
    import scenario_panel as SPN
    d = os.path.abspath(sys.argv[1])
    n_ep = int(sys.argv[sys.argv.index('--episodes') + 1]) if '--episodes' in sys.argv else 120
    for s_ in ('logs', 'scores'):
        os.makedirs(os.path.join(d, s_), exist_ok=True)
    cfp = os.path.join(d, 'config.json')
    cf0 = json.load(open(cfp)) if os.path.exists(cfp) else {}
    for k, v in DEFAULT.items():
        cf0.setdefault(k, v)
    json.dump(cf0, open(cfp, 'w'), ensure_ascii=False, indent=1)
    cf = cf0
    if not os.path.exists(os.path.join(d, 'policy.npz')):
        subprocess.run([VPY, os.path.join(HERE, 'rl4_train.py'), d, '--init'], capture_output=True, env={k: v for k, v in os.environ.items() if k != 'VIRTUAL_ENV'})
    epf = os.path.join(d, 'episodes.jsonl')
    done = [json.loads(l_) for l_ in open(epf)] if os.path.exists(epf) else []
    rng = np.random.default_rng(int(cf['seed']) + len(done))
    keys = list(cf['train_ctx']) + [k for k in cf['extra_ctx'] if not k.startswith('eval_')]   # eval_ 開頭的情境只用在評估
    k = len(done)
    while k < n_ep:
        tag = '%s_e%04d' % (cf['tag_prefix'], k)
        nz = int(cf.get('zero_first', 0)) * len(cf['eval_ctx'])
        if k < nz:                                                    # RL4-zero 基準（每個評估位置各一趟／輪）
            kind, key = 'zero', cf['eval_ctx'][k % len(cf['eval_ctx'])]
        elif cf['eval_every'] and (k - nz) % cf['eval_every'] == cf['eval_every'] - 1:
            kind, key = 'eval', cf['eval_ctx'][((k - nz) // cf['eval_every']) % len(cf['eval_ctx'])]
        else:
            kind, key = 'train', keys[int(rng.integers(len(keys)))]
        loc, env = ctx_env(cf, key)
        env.update(B_W=F_W, RL4='1', RL4_LOG=os.path.join(d, 'logs', tag), RL4_POLICY=os.path.join(d, 'policy.npz'), RL4_SEED=str(int(cf['seed']) + k),
                   RL4_RANGE=cf['range'], **{kk: str(v) for kk, v in cf['extra_env'].items()})
        if cf.get('grasp', 'rl') == 'off':                            # 12/18 第二階段：抓取固定原 F 選位＋原速（審查 g0 設定），RL 只管放盒／收臂
            env['RL4_GRASP'] = 'off'
        else:
            env.update(PICK_V_AUTO='1', PICK_V_AUTO_LIST='0.10,0.12,0.15', RL4_GRASP=cf.get('grasp', 'rl'))
        if kind in ('eval', 'zero'):
            env['RL4_DET'] = '1'
        if kind == 'zero':
            env['RL4_POLICY'] = os.path.join(d, 'no_policy.npz')     # 不存在 ⇒ 均值 0 ⇒ 動作 0（速度＝F）
        sc = SPN.run_one(tag, env)
        reap_mask()
        sp = os.path.join(d, 'scores', tag + '.json')
        json.dump(sc, open(sp, 'w'), ensure_ascii=False, indent=1, default=str)
        tr = train_step(d, tag, loc, sp) if kind == 'train' else dict(note='not_trained')
        rec = dict(k=k, tag=tag, kind=kind, ctx=key, loc=loc, t0=env.get('D2_WALKER_T0'), ok=sc.get('ok'), T=sc.get('T_seg'), why=sc.get('why'), jb=sc.get('jerk_base_rms'), ja=sc.get('jerk_arm_rms'),
                   ep=sc.get('close_ep_mm'), wd=sc.get('walker_dmin'), mile=sc.get('mile'), train=tr)
        with open(epf, 'a') as f:
            f.write(json.dumps(rec, default=str) + '\n')
        print('%s %s %s ok=%s T=%s f=%s ret=%s v=%s' % (tag, kind, key, rec['ok'], rec['T'], tr.get('f'), tr.get('ret'), tr.get('version')), flush=True)
        k += 1


if __name__ == '__main__':
    main()
