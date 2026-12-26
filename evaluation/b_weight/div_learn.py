#!/usr/bin/env python3
"""分工的強化學習，改設計（12/26 晚，Howard「分工在不同環境、障礙物、格局、任務順序下應該不一樣」）：學「這種分工在這個格局，真的控制器做不做得成、要多久」。
為什麼學這個：24 種隨機格局量出來，兩種做法都做得成時只差 0.5～0.8 秒；但紙上（幾何核對）最快的那個，真的做起來沿桌邊 2/14、放寬後 7/14 失敗，而至少有一個做得成的是 14/14、12/14；
  單看任何一個幾何量都分不出成敗。「被人擋住要不要換」則是規則就幾乎夠了（order_adv.py）。
動作（一次決定一種分工）：從哪一側、往哪邊經過、車頭轉多少、手從哪個方向伸、經過時的車速（或停下來）。W-GMPC、CBF、輪速與關節限制都不變。
學法：情境式的一步價值學習（等於選項的 Q 值）：每種格局把多種分工都用正式控制器離線實際開一次，學 Q＝成功機率與時間；用的時候挑「時間＋失敗代價」最小的。
用法：DIV_PY=div_learn.py div.sh collect <輸出.jsonl> <編號>（一個程序一種格局）"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import div_ceiling as D                                              # noqa: E402
import div_wide as DW                                                # noqa: E402


def collect(out, i, n_wide=5):
    t0 = time.time(); Y, CR, cx = D.load(i); c = np.array(cx['cyl']); g = np.random.default_rng(990000 + i); S = json.load(open(os.environ['M8_SCENE_REG'])); go = np.array(cx['goal'], float)
    st = np.r_[np.array(cx['start'], float), math.atan2(c[1] - cx['start'][1], c[0] - cx['start'][0])]; meta = dict(i=i, meta=1, **{k: cx[k] for k in ('start', 'goal', 'start_n', 'goal_n', 'n_chair', 'tab', 'cyl')})
    meta['boxes'] = [[round(float(x), 3) for x in (o['c'][0], o['c'][1], o['s'][0], o['s'][1], o['c'][2] + o['s'][2] / 2)] for o in S['walls'] + S['furniture'] if o['name'] != 'coffee_table']; R = [meta]
    if not CR.base_clear(st, 0.05) or not CR.base_clear(np.r_[go, 0.0], 0.05):
        meta['skip'] = '起點或下一站被家具擋住'; K = []
    else:
        t1 = time.time(); seen, K = set(), []
        for cd in D.cands(CR, c, st, go, 0.10):                       # 沿桌邊：每一側、每個方向留代價最低的（現行規則挑的就是第一個）
            if (cd['side'], cd['sg']) not in seen:
                seen.add((cd['side'], cd['sg'])); K.append(dict(cd, typ='edge'))
        t2 = time.time(); L, cnt = DW.wide(CR, cx, n=800, seed=i); W = DW.pick(L, 3) if L else []; left = [x for x in L if not any(x is y for y in W)]
        while len(W) < n_wide and left:                               # 其餘隨機挑（探索），不然只看得到紙上最快的那幾種
            W.append(left.pop(int(g.integers(len(left)))))
        K += [dict(cd, typ='wide') for cd in W]; meta.update(n_edge=len(seen), n_wide_ok=len(L), t_edge=round(t2 - t1, 1), t_wide=round(time.time() - t2, 1))
    v0 = os.environ.get('PICK_FLOW_V_RUN')
    for k, cd in enumerate(K):
        w = time.time(); v = cd.get('v')
        if v is None:                                                 # 沿桌邊：用這一組原本的經過速度
            os.environ.pop('PICK_FLOW_V_RUN', None) if v0 is None else os.environ.__setitem__('PICK_FLOW_V_RUN', v0)
        else:
            os.environ['PICK_FLOW_V_RUN'] = str(v)
        b = np.array(cd['base'][:2]); raw = cd.get('raw') or [cx['start']] + cd['via'] + [cd['bs'][:2], b.tolist(), (b + (float(np.hypot(*(np.array(cd['be']) - b))) + 0.15) * np.array(cd['e'])).tolist()] + cd['vn'] + [cx['goal']]
        P = D.smooth(raw) if cd.get('pth') is None else np.asarray(cd['pth'], float); s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; i0 = int(np.argmin(np.hypot(*(P - b).T))); u = s[i0] + np.arange(-2.0, 1.21, 0.1); u = np.clip(u, 0.0, s[-1])
        try:
            o = D.sim(Y, CR, cx, cd)
        except Exception as x:                                        # noqa: BLE001
            o = dict(end='例外 ' + repr(x)[:120])
        r3 = lambda z: [round(float(x), 3) for x in z]               # noqa: E731
        R.append(dict(i=i, k=k, typ=cd['typ'], v=0.10 if v is None else v, side=cd['side'], sg=cd['sg'], kh=cd['kh'], base=r3(cd['base']), a=r3(cd['a']), e=r3(cd['e']), flip=cd['flip'], q=r3(cd['q']), sig=round(cd['sig'], 4), cost=round(cd['cost'], 3), L0=round(cd['L0'], 2), L1=round(cd['L1'], 2),
                      px=r3(np.interp(u, s, P[:, 0])), py=r3(np.interp(u, s, P[:, 1])), wall=round(time.time() - w, 1), **o)); print(i, k, cd['typ'], R[-1]['v'], o.get('end'), o.get('T_all'), o.get('held'), R[-1]['wall'], flush=True)
    meta['wall'] = round(time.time() - t0, 1)
    with open(out, 'a') as f:
        f.write(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in R))


if __name__ == '__main__':
    if sys.argv[1] in ('collect', 'run'):
        collect(sys.argv[2], int(sys.argv[3]))
