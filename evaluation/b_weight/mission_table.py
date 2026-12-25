#!/usr/bin/env python3
"""完整任務（替身）的總表：每個 TAG 一列，可用 名稱=TAG,TAG 把幾趟平均成一列（12/25）。
欄位：到關好門、整趟、底盤／手臂急動（mission_score 的算法）、離行人最近（車身到人表面）、行駛時左右／車頭來回次數。
用法（在 evaluation/ 下、先載入 mission/config/task.env）：b_weight/mission_table.py TAG … 名稱=TAG,TAG …"""
import contextlib
import glob
import io
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.dirname(HERE), os.path.dirname(HERE) + '/motm_b']
R = {}
for f in glob.glob(ROOT + '/後續研究/*/runs/runs.jsonl') + glob.glob(ROOT + '/後續研究/B_學習式權重/*/runs.jsonl') + glob.glob(os.environ.get('RUNS', '/nonexistent')):
    for x in open(f, encoding='utf-8'):
        r = json.loads(x)
        if r.get('ok'):
            R[r['tag']] = r


def text(mod, tag):
    """把既有的單趟工具跑一次、收它印出的字（不重寫算法）。"""
    import subprocess
    return subprocess.run([sys.executable, os.path.join(HERE, mod), tag], capture_output=True, text=True, cwd=os.path.dirname(HERE)).stdout


def one(tag):
    r = R[tag]
    w, s = text('walker_stat.py', tag), text('smooth_cmp.py', tag)
    m = re.search(r'最近 (-?[\d.]+) m', w); z = re.search(r'來回 vx (\d+)／vy (\d+)／車頭 (\d+)', s)
    return dict(T=r['T_mission'], E=r['T_end'], jb=r['jerk_base_rms'], ja=r['jerk_arm_rms'], c=float(m[1]) if m else np.nan, vy=int(z[2]) if z else np.nan, yaw=int(z[3]) if z else np.nan)


print('| | 趟數 | 到關好門 s | 整趟 s | 底盤急動 | 手臂急動 | 離行人最近 m | 左右來回 次 | 車頭來回 次 |\n|---|---|---|---|---|---|---|---|---|')
for a in sys.argv[1:]:
    nm, tg = a.split('=') if '=' in a else (a, a)
    L = [one(t) for t in tg.split(',')]
    f = lambda k, d: ('%.' + str(d) + 'f') % np.mean([o[k] for o in L])   # noqa: E731
    print('| %s | %d | %s | %s | %s | %s | %.2f | %s | %s |' % (nm, len(L), f('T', 1), f('E', 1), f('jb', 2), f('ja', 2), min(o['c'] for o in L), f('vy', 0), f('yaw', 0)))
