#!/usr/bin/env python3
"""把淨空核對的 C 版接進控制器（從現在的正式檔產生；開關 CLEAR_C，預設 0 ⇒ 行為跟原來一樣）。用法：mk_clear.py <輸出資料夾> [來源 evaluation 資料夾]"""
import os, shutil, sys
O = sys.argv[1]; E = sys.argv[2] if len(sys.argv) > 2 else '/home/howardchen/masterthesis/evaluation'; H = os.path.dirname(os.path.abspath(__file__)); os.makedirs(O, exist_ok=True)


def mk(f, reps):
    s = open(os.path.join(E, f), encoding='utf-8').read()
    for a, b in reps:
        assert s.count(a) == 1, (f, a[:70], s.count(a))
        s = s.replace(a, b)
    compile(s, f, 'exec'); open(os.path.join(O, f), 'w', encoding='utf-8').write(s)


mk('door_clear_door_fast.py', [
    ("_SC = {}\n", "_SC = {}\nCLEAR_C = _os.environ.get('CLEAR_C', '0') == '1'                    # 12/27：1＝用 C 版（clear_c.c；同式、差在浮點捨入，17 倍快）；編不出來自動用回本檔的 Python 版\n\n\ndef c_impl():\n    if not CLEAR_C:\n        return None\n    import sys as _sys\n    import door_clear_c as _CC\n    return _CC.get(_sys.modules[__name__])\n"),
    ("def clear_door_fast(x, T_WH0):\n    qf, phi = np.asarray(x[:9], float), float(x[9])\n    fq = WB.FINGER_Q\n",
     "def clear_door_fast(x, T_WH0):\n    qf, phi = np.asarray(x[:9], float), float(x[9])\n    fq = WB.FINGER_Q\n    g = c_impl()\n    if g is not None:\n        sc = reuse_bound('self', qf[3:9], fq)\n        r = g.clear(x, T_WH0, fq, do_self=sc is None)\n        if r is not None:\n            if sc is None:\n                reuse_store('self', qf[3:9], fq, r['self'])\n            else:\n                r['self'] = sc\n            return r\n"),
    ("    qf, phi = np.asarray(x[:9], float), float(x[9])\n    sh, leaf = WB._static()\n    Rp = WB.Rz4(-phi)[:3, :3]\n    leaf_p = (leaf[0], Rp @ leaf[1], Rp, leaf[3])\n    T_WH = handle",
     "XX") if False else ("    只共用與手指開度無關的部分（正向運動學、門扇／立柱／橫桿幾何、非手指連桿的世界點雲），每組的剪枝與距離計算各自獨立 ⇒ 與逐組呼叫逐值相同。\"\"\"\n",
     "    只共用與手指開度無關的部分（正向運動學、門扇／立柱／橫桿幾何、非手指連桿的世界點雲），每組的剪枝與距離計算各自獨立 ⇒ 與逐組呼叫逐值相同。\"\"\"\n    g = c_impl()\n    if g is not None:\n        rs = [g.clear(x, T_WH0, fq) for fq in fqs]\n        if all(r is not None for r in rs):\n            out = rs[0]\n            for r in rs[1:]:\n                out = {k: (min(out[k], r[k]) if k != 'who' else out[k]) for k in out}\n            return out\n"),
])
s = open(os.path.join(O, 'door_clear_door_fast.py'), encoding='utf-8').read(); s += "\n\nc_impl()                                                              # 載入時就編譯、備好（不要拖到控制拍裡才做）\n"; open(os.path.join(O, 'door_clear_door_fast.py'), 'w', encoding='utf-8').write(s)
mk('rear_bin.py', [("    c, R, hs = box_world(qf[:3])\n    if T is None:\n", "    c, R, hs = box_world(qf[:3])\n    g = CF0.c_impl() if T is None and hasattr(CF0, 'c_impl') else None   # 12/27 C 版（CLEAR_C=1）\n    if g is not None:\n        r = g.bin_dist(qf, c, R, hs, cap)\n        if r is not None:\n            return r\n    if T is None:\n")])
mk('door_exit_ctrl.py', [("    def finger_bar(self, q9, phi):\n", "    def finger_bar(self, q9, phi):\n        import door_clear_door_fast as _CF\n        g = _CF.c_impl() if hasattr(_CF, 'c_impl') else None             # 12/27 C 版（CLEAR_C=1）\n        if g is not None:\n            v = g.finger_bar(q9, phi, self.T_WH_bind, self.finger_q)\n            if v is not None:\n                return v\n")])
mk('door_pass_ctrl.py', [
    ("    def _sweep(self, q, u, extra, j0, u_from, rec):\n        \"\"\"同一停法",
     "    def _sweep_c(self, Qs):\n        \"\"\"C 版淨空夠快，直接在控制程序裡逐點核（不派給計算池，少掉派工與等待）；取樣點、順序、判準同計算池版（含推抽屜時每點各自的抽屜開度）。\"\"\"\n        X = self._sweep_X(Qs)\n        ds = sys.modules.get('drawer_scene') if X.shape[1] > 10 else None\n        q0, n = (None if ds is None else float(ds.Q_OPEN[0])), 0\n        try:\n            for x in X:\n                if ds is not None:\n                    ds.set_open(float(x[10]))\n                c = CF.clear_door_fast(x, self.T_WH0)\n                n += 1\n                for k in KEYS:\n                    self.clear_min[k] = min(self.clear_min[k], float(c[k]))\n                bad = [k for k in KEYS if c[k] < W.THR[k]]\n                if bad:\n                    return dict(why='clearance', bad=bad, at={k: round(float(c[k]), 4) for k in KEYS}, who={k: str((c.get('who') or {}).get(k)) for k in bad}), n\n        finally:\n            if ds is not None:\n                ds.set_open(q0)\n        return None, n\n\n    def _sweep(self, q, u, extra, j0, u_from, rec):\n        \"\"\"同一停法"),
    ("                prev = qs; Qs.append(qs)\n            r_ = self._sweep_pooled(Qs)\n", "                prev = qs; Qs.append(qs)\n            r_ = self._sweep_c(Qs) if (getattr(CF, 'c_impl', None) is not None and CF.c_impl() is not None) else self._sweep_pooled(Qs)\n"),
])
for f in ('clear_c.c', 'door_clear_c.py'):
    shutil.copyfile(os.path.join(H, f), os.path.join(O, f))
print('ok', O)
