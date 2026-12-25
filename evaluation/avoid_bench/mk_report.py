#!/usr/bin/env python3
"""避障比較報告：把 report_final.py 的表塞進範本裡的 {{名稱}}。用法：mk_report.py 範本.md 輸出.md
名稱：steps_n1 steps_house wide_house wide_n1 methods_n1 methods_house need drop pred_house pred_n1 pred_old_house pred_old_n1 flip gz"""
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


G = dict(steps_n1=lambda: sec('steps', 0), steps_house=lambda: sec('steps', 1), wide_house=lambda: sec('wide', 0), wide_n1=lambda: sec('wide', 2), methods_n1=lambda: sec('methods', 0), methods_house=lambda: sec('methods', 1),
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
