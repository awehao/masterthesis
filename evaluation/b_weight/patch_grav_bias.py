#!/usr/bin/env python3
"""控制器的下垂估計隨手臂姿勢更新（12/26；ARM_GRAV_BIAS=1，預設關）。改 door_ahead_exec.py 一個檔，核准的控制器檔都不動。
現行：接近門把時量出手臂下垂多少，閉爪後就固定，之後夾圓柱、開抽屜、關門都用同一個值。
問題：手臂越往前伸，自重造成的下垂越大。抓門把時第 2 軸 12 mrad，抓抽屜把手時 30 mrad ⇒ 手低 5–6 mm，手指上下的空隙只有 7.4 mm（Isaac 553–560 每趟都是）。
做法：估計值＝抓門把時量到的＋（現在姿勢的重力 − 那時的重力）／關節剛度。重力用控制器自己的手臂質量模型，剛度用開門段本來就在用的 600 N·m/rad。
用法：patch_grav_bias.py --dry <資料夾>（只產生改好的副本並核對）／ --write（核對通過才換上）。Isaac、替身在跑時不能 --write。"""
import json
import os
import subprocess
import sys

E = '/home/howardchen/masterthesis/evaluation'
F = 'door_ahead_exec.py'

HEAD = '''GRAV_BIAS = os.environ.get('ARM_GRAV_BIAS', '0') == '1'           # 12/26 下垂估計隨手臂姿勢更新（patch_grav_bias.py）；預設關＝抓門把時量到的值一路用到底


class _GravBias:
    """anchor：抓門把段每次估計值有變就記下（估計值, 當時姿勢的重力）；apply：之後各段把估計值換成「記下的＋重力差／關節剛度」。"""
    def __init__(self):
        self.g = self.b = self.d0 = self.G0 = None
        self.kp = 600.0

    def _G(self, q):
        if self.g is None:
            import door_body_model as _BM
            import door_fast_kin as _FK
            import door_pass_ctrl as _P
            self.g = _FK.FastGravity2(_P.K, _BM.arm_bodies(_P.K))
        return np.asarray(self.g(np.r_[np.zeros(3), np.asarray(q, float)[3:9]]), float) / self.kp

    def anchor(self, ctrl, q):
        am = ctrl.cfg.arm_model
        b = np.asarray(am.bias, float)
        if self.b is None or not np.array_equal(b, self.b):
            self.kp = float(getattr(ctrl, 'joint_kp', self.kp))
            self.b, self.d0, self.G0 = b.copy(), b / np.asarray(am.alpha, float), self._G(q)

    def apply(self, ctrl, q):
        am = ctrl.cfg.arm_model
        am.bias = np.asarray(am.alpha, float) * (self.d0 + self._G(q) - self.G0)


'''


def once(s, a, b):
    assert s.count(a) == 1, (s.count(a), a[:90])
    return s.replace(a, b)


def patched():
    s = open(f'{E}/{F}').read()
    assert 'ARM_GRAV_BIAS' not in s, '已經套用過'
    s = once(s, "def _plant(S, cfg, q, s_prev, s_next, base):\n", HEAD + "def _plant(S, cfg, q, s_prev, s_next, base):\n")
    a = "                ctrl._q_meas = np.asarray(q, float).copy()            # 實測狀態（預測前）"
    i = s.index(a); assert s.count(a) == 1
    j = s.index('\n', i) + 1
    s = s[:j] + ("            if GRAV_BIAS and ctrl is not None:                         # 在預測之前更新：本拍的預測、求解、尾段都用同一個估計\n"
                 "                if mode == 'grasp':\n"
                 "                    _GB.anchor(ctrl, q)\n"
                 "                elif mode in ('pass', 'pick') and _GB.d0 is not None:\n"
                 "                    _GB.apply(ctrl, q)\n") + s[j:]
    a = "def _worker("
    i = s.index(a); assert s.count(a) == 1
    k = s.index('\n', s.index('):', i)) + 1
    s = s[:k] + "@@" + s[k:]
    return s


def finish(s):
    """把 _GB 的建立放在 _worker 說明字串之後。"""
    i = s.index('@@'); rest = s[i + 2:]
    q = rest.lstrip()
    ind = '    '
    if q.startswith('"""'):
        e = rest.index('"""', rest.index('"""') + 3) + 3
        e = rest.index('\n', e) + 1
        return s[:i] + rest[:e] + ind + "_GB = _GravBias()\n" + rest[e:]
    return s[:i] + ind + "_GB = _GravBias()\n" + rest


CHK = r'''
import importlib.util, json, sys, types
sys.path[:0] = [%(E)r + '/motm_b', %(E)r]
import numpy as np
sp = importlib.util.spec_from_file_location('new_', %(new)r); m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m)
al = np.full(6, 0.09501); d = np.array([.2, 12.2, -9.7, -1.1, 0., 0.]) * 1e-3
c = types.SimpleNamespace(cfg=types.SimpleNamespace(arm_model=types.SimpleNamespace(alpha=al, bias=al * d)), joint_kp=600.0)
G = m._GravBias(); qd = np.r_[1., 2., 3., -0.40, 0.06, 1.58, -1.46, -0.42, -0.115]; qh = np.r_[0., 0., 0., -0.26, 1.2, 1.81, -0.31, -0.96, -1.39]
G.anchor(c, qd); G.apply(c, qd); same = float(np.abs(c.cfg.arm_model.bias / al - d).max()); G.apply(c, qh); h = c.cfg.arm_model.bias / al * 1e3
import time; t = time.perf_counter(); [G.apply(c, qh) for _ in range(200)]; ms = (time.perf_counter() - t) * 5
print(json.dumps(dict(on=m.GRAV_BIAS, same=same, handle=h.round(1).tolist(), ms=round(ms, 3))))
'''


def check(d):
    r = subprocess.run([sys.executable, '-W', 'ignore', '-c', CHK % dict(E=E, new=f'{d}/{F}')], capture_output=True, text=True)
    if r.returncode:
        print(r.stderr[-1500:]); return False
    o = json.loads([x for x in r.stdout.splitlines() if x.startswith('{')][-1]); print(o)
    return o['on'] is False and o['same'] < 1e-12 and 24 < o['handle'][1] < 32 and o['ms'] < 1.0


if __name__ == '__main__':
    d = sys.argv[2] if len(sys.argv) > 2 else os.environ.get('PATCH_TMP', '/tmp/claude-1000/s/088362368120/scratchpad/grav_bias')
    os.makedirs(d, exist_ok=True); s = finish(patched()); compile(s, F, 'exec')
    with open(f'{d}/orig_{F}', 'w') as h:
        h.write(open(f'{E}/{F}').read())
    with open(f'{d}/{F}', 'w') as h:
        h.write(s)
    ok = check(d); print('核對', '通過' if ok else '不通過')
    if not ok:
        sys.exit(1)
    if sys.argv[1] == '--write':
        with open(f'{E}/{F}.new', 'w') as h:
            h.write(s)
        os.replace(f'{E}/{F}.new', f'{E}/{F}'); print('已換上', F)
