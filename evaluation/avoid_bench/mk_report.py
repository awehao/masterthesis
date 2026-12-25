#!/usr/bin/env python3
"""避障比較報告：把 report_final.py 的表塞進範本裡的 {{名稱}}。用法：mk_report.py 範本.md 輸出.md
名稱：steps_n1 steps_house near methods_n1 methods_house need drop pred_house pred_n1 pred_old_house pred_old_n1 flip gz（Gazebo）"""
import contextlib
import io
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import report_final as RF                                             # noqa: E402

RF.load()
T, NP, X = RF.T, RF.NP, '-psm40-pst-pw-sha60-shz0-sp-pp'


def cap(f, *a, **k):
    b = io.StringIO()
    with contextlib.redirect_stdout(b):
        f(*a, **k)
    return b.getvalue().strip()


def sec(w, i=None):
    """report_final.py 某一節的輸出；i＝第幾個「### 」小節（去掉標題）。"""
    sv, sys.argv = sys.argv, ['x', w]
    s = cap(RF.main)
    sys.argv = sv
    if i is None:
        return s
    p = re.split(r'(?m)^### .*$', s)[1:]
    return p[i].strip()


def predpart(i, j):
    """有沒有預測：第 i 節（0 住宅、1 難路線）的第 j 張表（0 新版、1 原本的）。"""
    p = [q for q in re.split(r'(?m)^(?=.*條路線$)', sec('pred', i)) if '|' in q]
    return p[j].strip()


GZ = [('你原本的', 'A'), ('原本的＋縮小 Shield', 'AT'), ('不做會車＋縮小 Shield', 'NT'), ('格點＋縮小 Shield', 'T'), ('先分走法＋掃描估行人＋縮小 Shield', 'TS'), ('＋路徑看未來位置＋磨平（建議）', 'TPA'), ('建議的，但不預測行人', 'TPAZ'),
      ('格點，拿掉 Shield', 'DSO'), ('格點，拿掉 CBF', 'TCO'), ('先分走法＋掃描，拿掉 CBF', 'TSCO'), ('不做會車、拿掉 CBF', 'NCO')]


def gz():
    """Gazebo：Howard 的 N2 20 條路線（gz_metrics.py 的輸出，各批合在一起；同一條路線成對比）。"""
    import glob
    import json
    have = set()
    for f in sorted(glob.glob(os.path.join(RF.E_ if hasattr(RF, 'E_') else os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究/D_避障比較/data/gazebo_20路線_*.jsonl'))):
        for x in open(f, encoding='utf-8'):
            r = json.loads(x)
            RF.D[('gz', r['name'], r['seed'])][r['method']] = r
            have.add(r['method'])
    ms = [m for m in GZ if m[1] in have and sum(m[1] in v for k, v in RF.D.items() if k[0] == 'gz') >= 20]
    return cap(RF.table, 'gz', ms, 'A')


G = dict(gz=gz, steps_n1=lambda: sec('steps', 0), steps_house=lambda: sec('steps', 1), near=lambda: sec('near', 0), methods_n1=lambda: sec('methods', 0), methods_house=lambda: sec('methods', 1),
         need=lambda: sec('need', 0), drop=lambda: sec('drop', 0), pred_house=lambda: predpart(0, 0), pred_old_house=lambda: predpart(0, 1), pred_n1=lambda: predpart(1, 0), pred_old_n1=lambda: predpart(1, 1), flip=lambda: sec('flip'))
if __name__ == '__main__':
    t = open(sys.argv[1], encoding='utf-8').read()
    for n in sorted(set(re.findall(r'\{\{(\w+)\}\}', t))):
        if n in G:
            t = t.replace('{{%s}}' % n, G[n]())
        else:
            print('沒有這個名稱：', n)
    open(sys.argv[2], 'w', encoding='utf-8').write(t)
    print('寫好', sys.argv[2], len(t), '字')
