"""後續研究 B：開訓前準備 RL 的基準倍率（動作 0＝這組）。12/15。

來源優先序：段落策略搜尋 search_policy_1 的 CMA-ES 最終均值 ⇒ 沒有就用固定權重驗證 validate_fixed_1 選到的那組。
搜尋用的是原包裝語意（手臂作用模式套兩次），RL 用 B_W_ONCE（只套一次）⇒ 換算成實際倍率：
  drive（穿門 DRIVE、RETURN；手臂保持模式）＝名目；reach、carry（手臂作用模式）＝名目²。
寫入 <RL 資料夾>/config.json 的 base（其餘欄位保留）。用法：rl_prepare.py <RL 資料夾>"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from rl_loop import DEFAULT                                           # noqa: E402
from search_fixed import KEYS, mult_of                                # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
BW = os.path.join(ROOT, '後續研究', 'B_學習式權重')


def nominal_groups():
    pol = os.path.join(BW, 'search_policy_1')
    if os.path.exists(os.path.join(pol, 'state.json')):
        cf = json.load(open(os.path.join(pol, 'config.json')))
        st = json.load(open(os.path.join(pol, 'state.json')))
        G = mult_of(st['m'], cf['knobs'], cf.get('base_mult'))
        return G, 'search_policy_1 CMA-ES 均值（第 %d 代）' % st.get('gen', -1)
    sm = os.path.join(BW, 'validate_fixed_1', 'summary.json')
    if os.path.exists(sm):
        s = json.load(open(sm))
        m = s[s['pick']]['mult']
        return {g: dict(m) for g in ('drive', 'reach', 'carry')}, 'validate_fixed_1 選用 %s' % s['pick']
    return {g: dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0) for g in ('drive', 'reach', 'carry')}, '原權重（沒有搜尋結果）'


def main():
    d = sys.argv[1]
    os.makedirs(d, exist_ok=True)
    G, src = nominal_groups()
    eff = {g: {k: (float(G[g][k]) if g == 'drive' else float(G[g][k]) ** 2) for k in KEYS} for g in G}
    base = ';'.join('%s=%s' % (g, ','.join('%.4g' % eff[g][k] for k in KEYS)) for g in ('drive', 'reach', 'carry'))
    cfp = os.path.join(d, 'config.json')
    cf = dict(DEFAULT, **(json.load(open(cfp)) if os.path.exists(cfp) else {}))
    cf.update(base=base, base_src=src, base_nominal={g: {k: round(float(G[g][k]), 4) for k in KEYS} for g in G},
              base_note='搜尋為原包裝語意（作用模式套兩次）⇒ RL（B_W_ONCE）實際倍率：drive＝名目、reach／carry＝名目²')
    json.dump(cf, open(cfp, 'w'), ensure_ascii=False, indent=1)
    print(json.dumps(dict(base=base, src=src), ensure_ascii=False))


if __name__ == '__main__':
    main()
