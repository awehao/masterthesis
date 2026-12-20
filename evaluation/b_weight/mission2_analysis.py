"""新 ka 完整住宅任務驗證分析（mission_check2_1：P＝F（ka 5）、K12＝ka 12.5、K20＝ka 20；三組都是放盒＋收臂 ×1.5＋分任務查表，
開門／抽屜把手／回程門把維持原權重）。另列 12/16 mission_check_1 的 O（整趟原權重）／L（查表 F、原速）作參考（較舊程式版本，不直接成對比）。
每趟：成功、交權→回程關門 T、整趟底盤／手臂 jerk、各操作段時間與 jerk（取圓柱 cyl、取筆 drawer_pen 是新 ka 作用的段）、控制拍 >50 ms。
用法：mission2_analysis.py [輸出 json]"""
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
B = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重')
SETS = [('O', '原主線（無倍率、原速；12/20 重跑）'), ('P', 'ka 5（P6 設定）'), ('K12', 'ka 12.5'), ('K20', 'ka 20'), ('K12c', 'ka 12.5 只用於圓柱（筆 ka 5）'), ('K12d', '同 K12c 但行駛段原權重')]
REF = [('O', '12/16 原權重 O'), ('L', '12/16 查表 F（原速）')]
OPS = ['door', 'cyl', 'drawer_pen', 'drawer_close', 'return_door', 'home']


def load(d):
    f = os.path.join(B, d, 'runs.jsonl')
    return [json.loads(l) for l in open(f)] if os.path.exists(f) else []


def cell(rows, k):
    xs = [r for r in rows if r['tag'].split('_')[1] == k]
    ok = [r for r in xs if r.get('ok')]
    m = lambda a, d=2: None if not a else round(float(np.mean(a)), d)   # noqa: E731
    out = dict(n=len(xs), n_ok=len(ok), tags=[r['tag'] for r in xs], fail=[(r['tag'], r.get('why')) for r in xs if not r.get('ok')],
               T=[r['T_mission'] for r in ok], T_mean=m([r['T_mission'] for r in ok]), jb=m([r['jerk_base_rms'] for r in ok], 3),
               ja=m([r['jerk_arm_rms'] for r in ok], 3),
               over50=None if not ok else round(100.0 * sum((r.get('ticks') or {}).get('over50', 0) for r in ok) / max(1, sum((r.get('ticks') or {}).get('n', 0) for r in ok)), 3))
    out['ops'] = {}
    for op in OPS:
        v = [r['ops'][op] for r in ok if r.get('ops', {}).get(op, {}).get('state') == 'done']
        out['ops'][op] = dict(t=m([x['t'] for x in v]), jb=m([x['jerk_base_rms'] for x in v], 3), ja=m([x['jerk_arm_rms'] for x in v], 3))
    return out


def main():
    new, old = load('mission_check2_1'), load('mission_check_1')
    res = dict(sets={k: dict(name=n, **cell(new, k)) for k, n in SETS}, ref={k: dict(name=n, **cell(old, k)) for k, n in REF})
    for grp in ('sets', 'ref'):
        print('== ' + ('本次（放盒＋收臂 ×1.5）' if grp == 'sets' else '12/16 參考（舊版程式、原速）'))
        for k, c in res[grp].items():
            print(f"  {c['name']:<16} 成功 {c['n_ok']}/{c['n']} | 交權→回程關門 {c['T']}（平均 {c['T_mean']} s）| 整趟 jb {c['jb']} ja {c['ja']} | >50 ms {c['over50']}%"
                  + (f" | 失敗 {c['fail']}" if c['fail'] else ''))
            print('     ' + '｜'.join(f"{op} {c['ops'][op]['t']} s jb {c['ops'][op]['jb']} ja {c['ops'][op]['ja']}" for op in ('cyl', 'drawer_pen', 'door')))
    # 同種子成對（只取兩邊都成功的種子；同種子多趟成功取第一趟）：P vs K12c、原主線 O vs K12c
    seed = lambda t: int(re.match(r's(\d+)', t.split('_')[2]).group(1))   # noqa: E731
    first = {}
    for r in new:
        if r.get('ok'):
            first.setdefault((r['tag'].split('_')[1], seed(r['tag'])), r)
    for A, Bk in (('P', 'K12c'), ('O', 'K12c'), ('O', 'K12d'), ('K12c', 'K12d')):
        pairs = []
        for s in sorted({s for (_, s) in first}):
            if (A, s) in first and (Bk, s) in first:
                a, b = first[(A, s)], first[(Bk, s)]
                pairs.append(dict(seed=s, A=a['tag'], B=b['tag'], dT=round(b['T_mission'] - a['T_mission'], 2),
                                  whole_ja=(a['jerk_arm_rms'], b['jerk_arm_rms']), whole_jb=(a['jerk_base_rms'], b['jerk_base_rms']),
                                  **{f'd_{op}_t': round(b['ops'][op]['t'] - a['ops'][op]['t'], 2) for op in ('cyl', 'drawer_pen')},
                                  cyl_ja=(a['ops']['cyl']['jerk_arm_rms'], b['ops']['cyl']['jerk_arm_rms']),
                                  cyl_jb=(a['ops']['cyl']['jerk_base_rms'], b['ops']['cyl']['jerk_base_rms'])))
        res['pairs_%s_%s' % (A, Bk)] = pairs
        print('== 同種子 %s vs %s（%s − %s）' % (A, Bk, Bk, A))
        for p in pairs:
            print(f"  種子 {p['seed']}: 整趟 {p['dT']:+} s ja {p['whole_ja'][0]:.3f}→{p['whole_ja'][1]:.3f} jb {p['whole_jb'][0]:.3f}→{p['whole_jb'][1]:.3f} | 圓柱段 {p['d_cyl_t']:+} s ja {p['cyl_ja'][0]:.3f}→{p['cyl_ja'][1]:.3f} jb {p['cyl_jb'][0]:.3f}→{p['cyl_jb'][1]:.3f} | 筆段 {p['d_drawer_pen_t']:+} s")
    if len(sys.argv) > 1:
        json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
