#!/usr/bin/env python3
"""launch 加一個開關 NAV_VYMAX：只壓 GMPC 的側移速度上限（側移必要性對照；同離線對照台的 -vy0）。沒設＝原行為。
用法：vymax_patch.py [--write]；沒加 --write 只檢查能不能套用。Isaac、替身、Gazebo 在跑時不要套用（install 是連到原始碼的捷徑，改了立刻生效）。"""
import os
import sys

F = '/home/howardchen/masterthesis/src/my_omnibot_description/launch/omni_bot_dynamic.launch.py'
s = open(F).read()
if 'NAV_VYMAX' in s:
    print('已經套用過'); sys.exit(0)
a = "                   'v_nominal': min(0.26, float(os.environ['NAV_VMAX']))} if os.environ.get('NAV_VMAX') else {})\n"
assert s.count(a) == 1
s = s.replace(a, a + "    if os.environ.get('NAV_VYMAX'):                                    # 12/26 側移必要性對照：只壓 GMPC 的側移上限（0.001＝不能側移，只能前進＋轉向）；未設＝原行為\n"
                     "        _vmax_over = {**_vmax_over, 'vy_max': float(os.environ['NAV_VYMAX'])}\n")
compile(s, F, 'exec')
if '--write' in sys.argv:
    with open(F + '.new', 'w') as h:
        h.write(s)
    os.replace(F + '.new', F)
    print('已套用')
else:
    print('可以套用')
