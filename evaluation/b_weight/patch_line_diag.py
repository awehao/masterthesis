#!/usr/bin/env python3
"""只加紀錄、不改行為（12/26）：手開始沿抓取線往前滑那一刻，把「展開→抓取線」的混合進度 bp 和手離線起點的偏差（左右、上下、前後 mm）寫進事件 pick_line_start。
用來確認夾圓柱時左右偏的原因：混合還沒做完（bp<1）就開始往前滑。用法：patch_line_diag.py --dry｜--write（實跑中不能 --write）。"""
import os
import sys

F = '/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py'
s = open(F).read()
a = "                    self._ev('pick_line_start', el=round(el, 2))\n"
b = ("                    ple_ = self.T_grasp[:3, :3].T @ (Tc[:3, 3] - self._T_line(self._dl())[:3, 3])\n"
     "                    self._ev('pick_line_start', el=round(el, 2), bp=round(float(getattr(self, '_bp', -1.0)), 3), off_mm=[round(float(x) * 1e3, 1) for x in ple_])\n")
if 'off_mm=' in s:
    print('已經有了'); sys.exit(0)
assert s.count(a) == 1, s.count(a)
s = s.replace(a, b); compile(s, F, 'exec')
if sys.argv[1] == '--write':
    open(F + '.new', 'w').write(s); os.replace(F + '.new', F); print('已換上')
else:
    print('可以套用')
