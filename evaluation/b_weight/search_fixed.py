#!/usr/bin/env python3
"""後續研究 B：最佳固定權重搜尋（對照組）。CMA-ES 在對數倍率空間搜尋 B_W，每組候選在幾個情境（圓柱種子×行人時間偏移）各跑一趟茶几段替身。
用法：python3 search_fixed.py <搜尋資料夾> [--gens N]
  段落策略：config 的 knobs 寫成 'drive.kq'、'reach.ka'、'carry.kw' 這類（組＝drive／reach／carry），base_mult＝起點與其他段落的倍率（最佳固定權重）⇒ 候選以 B_W_POLICY 跑
  資料夾內 config.json（第一次自動寫預設值，可先改再跑）：knobs（要搜尋的倍率）、contexts、lam、sigma0、bounds、目標函數權重。
  狀態存 state.json、逐趟結果存 evals.jsonl；中斷後重跑同一指令會從上次的世代接續（已跑完的趟直接讀結果）。
目標（越小越好）：情境平均 [ T_seg/T_ref ＋ λ_s·(底盤加加速度/ref＋手臂加加速度/ref)/2 ＋ λ_e·閉爪誤差/ref ＋ pen_rt·超過 50 ms 的拍(%) ]，失敗趟 ＝ FAIL，離行人 < D_SAFE 再加 PEN_SAFE。
ref＝原權重在該情境的基準趟（config.baseline_tags；沒有就先跑）。"""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cmaes                                                          # noqa: E402
import seg_score                                                      # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
D = os.path.join(ROOT, 'evaluation', 'results', 'motm_direct', 'd2')
KEYS = ('kq', 'kb', 'ka', 'kw')
DEFAULT = dict(knobs=['kq', 'kb', 'ka', 'kw'], contexts=[dict(CYL_SEED=1, D2_WALKER_T0=58), dict(CYL_SEED=2, D2_WALKER_T0=40), dict(CYL_SEED=3, D2_WALKER_T0=75)],
               lam=8, sigma0=0.6, log_lo=math.log(0.2), log_hi=math.log(5.0), seed=20261215, lam_s=0.3, lam_e=0.2, fail=3.0, d_safe=0.30, pen_safe=0.5, pen_rt=0.2,
               baseline_tags=None, tag_prefix='bf')


def run_seg(tag, env):
    """跑一趟茶几段（已有結果就直接讀）。"""
    if not os.path.exists(os.path.join(D, tag + '_stub.json')):
        for _ in range(60):                                           # 起跑前 CPU ≤ 75 °C
            try:
                if int(open('/sys/class/hwmon/hwmon2/temp1_input').read()) <= 75000:
                    break
            except Exception:                                         # noqa: BLE001
                break
            time.sleep(10)
        args = ['bash', os.path.join(ROOT, 'mission', 'launch', 'run_seg.sh'), tag] + ['%s=%s' % kv for kv in env.items()]
        subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(150):
            if os.path.exists(os.path.join(D, tag + '_stub.json')) or os.path.exists(os.path.join(D, tag + 'r_stub.json')):
                break
            time.sleep(5)
        time.sleep(15)
        for _ in range(40):
            if subprocess.run(['pgrep', '-f', '[r]un_d2_stub.sh'], stdout=subprocess.DEVNULL).returncode != 0:
                break
            time.sleep(3)
        if not os.path.exists(os.path.join(D, tag + '_stub.json')) and os.path.exists(os.path.join(D, tag + 'r_stub.json')):
            tag = tag + 'r'                                           # Nav2 看門狗重跑過
    try:
        r = seg_score.score(tag)
    except Exception as e:                                            # noqa: BLE001
        r = dict(tag=tag, ok=False, why=['score_error:' + repr(e)[:200]])
    return r


def cost(rs, refs, cf):
    """各情境成本與平均。"""
    parts = []
    for r, ref in zip(rs, refs):
        if not r.get('ok') or r.get('T_seg') is None:
            parts.append(dict(J=cf['fail'], fail=True)); continue
        j = float(r['T_seg']) / float(ref['T_seg'])
        js = 0.5 * (float(r['jerk_base_rms']) / float(ref['jerk_base_rms']) + float(r['jerk_arm_rms']) / float(ref['jerk_arm_rms']))
        je = float(r.get('close_ep_mm') or ref['close_ep_mm']) / float(ref['close_ep_mm'])
        J = j + cf['lam_s'] * js + cf['lam_e'] * je
        if r.get('walker_dmin') is not None and float(r['walker_dmin']) < cf['d_safe']:
            J += cf['pen_safe']
        tk = r.get('ticks') or {}
        if tk.get('n'):                                               # 即時性：控制拍往返超過 50 ms 的比例（每 1% 加 pen_rt；Isaac 上會變成晚到收尾）
            J += cf['pen_rt'] * 100.0 * float(tk['over50']) / float(tk['n'])
        parts.append(dict(J=round(J, 4), t=round(j, 4), s=round(js, 4), e=round(je, 4)))
    return float(np.mean([p['J'] for p in parts])), parts


def mult_of(x, knobs, base=None):
    """固定倍率（knobs＝kq…）；段落策略（knobs＝'drive.kq' 這類）回各組倍率 dict。"""
    b = dict(dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0), **(base or {}))
    if any('.' in k for k in knobs):
        G = {g: dict(b) for g in ('drive', 'reach', 'carry')}
        for k, v in zip(knobs, x):
            g, kk = k.split('.')
            G[g][kk] = round(float(math.exp(v)), 4)
        return G
    m = dict(b)
    for k, v in zip(knobs, x):
        m[k] = round(float(math.exp(v)), 4)
    return m


def env_of(m, base=None):
    fmt = lambda d: ','.join(str(d[k]) for k in KEYS)                 # noqa: E731
    if 'drive' in m:                                                  # 段落策略：其餘段落＝base
        return dict(B_W=fmt(dict(dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0), **(base or {}))), B_W_POLICY=';'.join('%s=%s' % (g, fmt(m[g])) for g in ('drive', 'reach', 'carry')))
    return dict(B_W=fmt(m))


def main():
    out = sys.argv[1]
    gens = int(sys.argv[sys.argv.index('--gens') + 1]) if '--gens' in sys.argv else 5
    os.makedirs(out, exist_ok=True)
    cfp = os.path.join(out, 'config.json')
    if not os.path.exists(cfp):
        json.dump(DEFAULT, open(cfp, 'w'), ensure_ascii=False, indent=1)
    cf = dict(DEFAULT, **json.load(open(cfp)))
    knobs, ctxs = cf['knobs'], cf['contexts']
    log = open(os.path.join(out, 'evals.jsonl'), 'a')
    # 基準（原權重）：每個情境一趟
    btags = cf.get('baseline_tags') or ['%s_base_c%d' % (cf['tag_prefix'], i) for i in range(len(ctxs))]
    refs = []
    for i, (tg, cx) in enumerate(zip(btags, ctxs)):
        r = run_seg(tg, cx)
        refs.append(r)
        print('baseline c%d %s ok=%s T=%s' % (i, r.get('tag'), r.get('ok'), r.get('T_seg')), flush=True)
        if not r.get('ok'):
            print('基準趟失敗 ⇒ 停（先查原因或換情境）', flush=True)
            return
    stp = os.path.join(out, 'state.json')
    if os.path.exists(stp):
        es = cmaes.CMAES.load(json.load(open(stp)))
    else:
        base = cf.get('base_mult') or {}
        x0 = np.array([math.log(float(base.get(k.split('.')[-1], 1.0))) for k in knobs])   # 起點＝base（段落策略從最佳固定權重起算）
        es = cmaes.CMAES(x0, cf['sigma0'], lam=cf['lam'], seed=cf['seed'], lo=[cf['log_lo']] * len(knobs), hi=[cf['log_hi']] * len(knobs))
    best = None
    while es.gen < gens:
        X = es.ask()
        f = []
        for i, x in enumerate(X):
            m = mult_of(x, knobs, cf.get('base_mult'))
            ev_ = env_of(m, cf.get('base_mult'))
            bw = ev_.get('B_W_POLICY') or ev_['B_W']
            rs = [run_seg('%s_g%d_%d_c%d' % (cf['tag_prefix'], es.gen, i, j), dict(cx, **ev_)) for j, cx in enumerate(ctxs)]
            J, parts = cost(rs, refs, cf)
            f.append(J)
            rec = dict(gen=es.gen, i=i, x=[round(float(v), 4) for v in x], mult=m, J=round(J, 4), parts=parts, tags=[r.get('tag') for r in rs],
                       T=[r.get('T_seg') for r in rs], ok=[r.get('ok') for r in rs], t=time.strftime('%m-%d %H:%M'))
            log.write(json.dumps(rec, ensure_ascii=False) + '\n'); log.flush()
            print('g%d #%d J=%.4f mult=%s T=%s ok=%s' % (es.gen, i, J, bw, rec['T'], rec['ok']), flush=True)
            if best is None or J < best[0]:
                best = (J, m)
        es.tell(X, f)
        json.dump(es.state(), open(stp, 'w'))
        print('gen %d done: best_in_gen J=%.4f mean_mult=%s sigma=%.3f' % (es.gen, min(f), mult_of(es.m, knobs, cf.get('base_mult')), es.sigma), flush=True)
    print('search done; mean=%s best=%s' % (mult_of(es.m, knobs, cf.get('base_mult')), best), flush=True)


if __name__ == '__main__':
    main()
