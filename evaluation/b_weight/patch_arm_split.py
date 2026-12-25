#!/usr/bin/env python3
"""把手臂模型的關閉開關拆成兩個（12/26）：W2_DIRECT=2＝控制器不知道手臂慢半拍（下垂照樣知道）；=3＝不知道下垂（慢半拍照樣知道）。
=1（兩個都不知道）與不設（兩個都知道）完全不變，--dry 會逐值核對。
用法：patch_arm_split.py --dry <資料夾>（只在那裡產生改好的副本並核對）／ --write（核對通過才換上；原檔備份在 --dry 資料夾）
Isaac、替身在跑時不能 --write（控制器檔會被登錄核對雜湊）。"""
import json
import os
import subprocess
import sys

E = '/home/howardchen/masterthesis/evaluation'
A, B = 'bottle_s0_ctrl.py', 'door_motm_grasp_ctrl.py'


def once(s, a, b):
    assert s.count(a) == 1, (s.count(a), a[:90])
    return s.replace(a, b)


def patched():
    s = open(f'{E}/{A}').read()
    assert 'W2_SPLIT' not in s, '已經套用過'
    s = once(s, "W2_DIRECT = os.environ.get('W2_DIRECT', '0') == '1'                    # W2 消融 E：直接積分模型（預設關；apply_w2_switches.py）\n",
             "W2_DIRECT = os.environ.get('W2_DIRECT', '0') == '1'                    # W2 消融 E：直接積分模型（預設關；apply_w2_switches.py）\n"
             "W2_SPLIT = os.environ.get('W2_DIRECT', '0')                            # 12/26 拆成兩部分：'2'＝不知道手臂慢半拍（下垂照樣知道）、'3'＝不知道下垂（慢半拍照樣知道）；其他值不作用（patch_arm_split.py）\n")
    s = once(s, "    else:\n        am = S.ArmSetpointModel(alpha=np.asarray(ident['alpha'], float), bias=np.asarray(ident['bias_rad'], float), phys_dt=ident['phys_dt_measured_s'])\n",
             "    elif W2_SPLIT == '2':                                             # 模型以為手臂一步就到命令＋下垂；下垂的量測仍用真的反應時間（alpha_obs），估到的值和原本相同\n"
             "        a_ = np.full(S.NS, 1.0 - 1e-6)\n"
             "        am = S.ArmSetpointModel(alpha=a_, bias=a_ * np.asarray(ident['bias_rad'], float) / np.asarray(ident['alpha'], float), phys_dt=ident['phys_dt_measured_s'])\n"
             "        am.alpha_obs = np.asarray(ident['alpha'], float)\n"
             "    elif W2_SPLIT == '3':                                             # 反應時間照原本，下垂恆 0（任何寫入都歸零）\n"
             "        am = _DirectRateModel(alpha=np.asarray(ident['alpha'], float), bias=np.zeros(S.NS), phys_dt=ident['phys_dt_measured_s'])\n"
             "    else:\n        am = S.ArmSetpointModel(alpha=np.asarray(ident['alpha'], float), bias=np.asarray(ident['bias_rad'], float), phys_dt=ident['phys_dt_measured_s'])\n")
    g = open(f'{E}/{B}').read()
    g = once(g, "self._bo = OI.IntervalOffsetObserver(al, PHYS, tau_s=BIAS_OBS_TAU, max_rad=0.3, d0=self._bo_d0)",
             "self._bo = OI.IntervalOffsetObserver(getattr(self.cfg.arm_model, 'alpha_obs', al), PHYS, tau_s=BIAS_OBS_TAU, max_rad=0.3, d0=self._bo_d0)   # alpha_obs：只有 W2_DIRECT=2 才有（量下垂仍用真的反應時間）")
    return {A: s, B: g}


CHK = r'''
import importlib.util, json, os, sys
sys.path[:0] = [%(E)r + '/motm_b', %(E)r]
import numpy as np
def load(p, n):
    sp = importlib.util.spec_from_file_location(n, p); m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m); return m
new, old = load(%(new)r, 'new_'), load(%(old)r, 'old_')
ident = json.load(open(%(E)r + '/results/wgmpc_arm_sp_ident_free4.json')); w = os.environ.get('W2_DIRECT', '0'); al = np.asarray(ident['alpha'], float)
a, b = new.make_cfg(ident), old.make_cfg(ident); d = np.array([.4, 8.6, -7., -.8, 1., -.2]) * 1e-3
a.arm_model.bias = np.asarray(a.arm_model.alpha) * d
o = dict(w=w, kind=type(a.arm_model).__name__, alpha=float(a.arm_model.alpha[0]), hold=(np.asarray(a.arm_model.bias) / np.asarray(a.arm_model.alpha) * 1e3).round(6).tolist(), obs=float(getattr(a.arm_model, 'alpha_obs', a.arm_model.alpha)[0]))
if w in ('0', '1'):
    b.arm_model.bias = np.asarray(b.arm_model.alpha) * d
    o['same'] = bool(type(a.arm_model).__name__ == type(b.arm_model).__name__ and np.array_equal(a.arm_model.alpha, b.arm_model.alpha) and np.array_equal(a.arm_model.bias, b.arm_model.bias) and all(np.array_equal(np.asarray(getattr(a, k)), np.asarray(getattr(b, k))) for k in a.__dataclass_fields__ if k != 'arm_model'))
print(json.dumps(o))
'''


def check(d):
    ok = True
    for w in ('0', '1', '2', '3'):
        r = subprocess.run([sys.executable, '-W', 'ignore', '-c', CHK % dict(E=E, new=f'{d}/{A}', old=f'{d}/orig_{A}')], capture_output=True, text=True, env=dict(os.environ, W2_DIRECT=w))
        if r.returncode:
            print(r.stderr[-1500:]); return False
        o = json.loads(r.stdout.strip().splitlines()[-1]); print(o)
        ok &= {'0': o.get('same') is True, '1': o.get('same') is True, '2': o['alpha'] > 0.9999 and abs(o['hold'][1] - 8.6) < 1e-6 and abs(o['obs'] - 0.095) < 1e-3, '3': abs(o['alpha'] - 0.095) < 1e-3 and not any(o['hold'])}[w]
    return ok


if __name__ == '__main__':
    d = sys.argv[2] if len(sys.argv) > 2 else os.environ.get('PATCH_TMP', '/tmp/claude-1000/s/088362368120/scratchpad/arm_split')
    os.makedirs(d, exist_ok=True); P = patched()
    for f, s in P.items():
        open(f'{d}/orig_{f}', 'w').write(open(f'{E}/{f}').read()); open(f'{d}/{f}', 'w').write(s); compile(s, f, 'exec')
    ok = check(d); print('核對', '通過' if ok else '不通過')
    if not ok:
        sys.exit(1)
    if sys.argv[1] == '--write':
        for f in P:
            with open(f'{E}/{f}.new', 'w') as h:
                h.write(P[f])
            os.replace(f'{E}/{f}.new', f'{E}/{f}')
        print('已換上', list(P))
