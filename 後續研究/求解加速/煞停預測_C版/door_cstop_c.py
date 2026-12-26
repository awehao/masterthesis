"""停止模擬的 C 版接口（12/27；door_cstop.CStop.sim 用，CSTOP_C=1 才啟用）。
開門每一步都要先預測「現在煞停會不會撞到」：從現在的狀態一步一步往前推到停穩（約 25 拍），純 Python 一次約 15–20 ms，是開門算不完 50 ms 的主因。
cstop_c.c 逐式照 Python 版寫（同順序、同門檻、同停止條件），結果只差浮點捨入；本檔負責把參數與狀態轉成 C 陣列、結果轉回原本的格式。
第一次使用時用 gcc 編譯到 ~/.cache/masterthesis（檔名帶原始碼雜湊）；編不出來、狀態格式不合 ⇒ 回 None，呼叫端照用 Python 版。"""
import ctypes as C
import hashlib
import os
import subprocess
import tempfile

import numpy as np

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cstop_c.c')
WHY = {1: 'ik_fail', 2: 'arm_rate', 3: 'arm_acc', 4: 'wheel_v', 5: 'setpoint_limit', 6: 'ik_joint_limit', 7: 'manipulability', 8: 'arm_rate_acc_empty', 9: 'not_settled'}
D = C.c_double
_LIB = None


class Par(C.Structure):
    _fields_ = [('O', D * 16 * 9), ('k', D * 3 * 9), ('ax', D * 3 * 9), ('tail', D * 16), ('ck', D * 3 * 6), ('Mk', D * 6), ('Msuf', D * 6), ('gvec', D * 3), ('T_WE', D * 16), ('phi_bind', D),
                ('off0', D * 6), ('G0', D * 6), ('kp', D), ('tau', D * 6), ('al', D * 6), ('bias', D * 6), ('lim_lo', D * 6), ('lim_hi', D * 6), ('q_lo', D * 6), ('q_hi', D * 6), ('WM', D * 3 * 4), ('A_BASE', D * 3), ('HOLD_V', D * 3),
                ('PHYS', D), ('DT', D), ('T_STOP', D), ('K_HOLD', D), ('HOLD_DEAD', D), ('ARM_CMD_SETTLE', D), ('va', D), ('A_ARM', D), ('W_LIM', D), ('SIG_FLOOR', D), ('ff_tau', D), ('ff_V0', D),
                ('still_arm', D), ('still_base', D), ('still_yaw', D), ('still_door', D), ('h', D),
                ('pri', C.c_long * 9), ('NPH', C.c_long), ('D_STEPS', C.c_long), ('need', C.c_long), ('acc_blend', C.c_long), ('base_ramp', C.c_long), ('ff_on', C.c_long), ('nref', C.c_long)]


def lib():
    """載入（必要時編譯）；失敗丟例外。"""
    global _LIB
    if _LIB is None:
        src = open(SRC, 'rb').read(); d = os.path.join(os.path.expanduser('~'), '.cache', 'masterthesis'); os.makedirs(d, exist_ok=True)
        so = os.path.join(d, 'cstop_c_%s.so' % hashlib.sha256(src).hexdigest()[:16])
        if not os.path.exists(so):
            fd, tmp = tempfile.mkstemp(suffix='.so', dir=d); os.close(fd)
            subprocess.run(['gcc', '-O2', '-fPIC', '-shared', '-o', tmp, SRC, '-lm'], check=True, capture_output=True, timeout=60); os.replace(tmp, so)
        L = C.CDLL(so); P = C.c_void_p
        L.cstop_sim.argtypes = [C.POINTER(Par), P, P, P, P, P, D, D, P, C.c_long, D, P, P, P, D, C.c_long, P, P, P, P, P, C.POINTER(C.c_long), P]; L.cstop_sim.restype = C.c_int
        _LIB = L
    return _LIB


def _put(f, a):
    np.ctypeslib.as_array(f)[...] = np.asarray(a, float).reshape(np.ctypeslib.as_array(f).shape)


def _p(a):
    return None if a is None else a.ctypes.data                       # 傳整數位址；data_as 每次都留循環參照，整批回收會變頻繁（12/27）


class CSim:
    def __init__(self, cs, mod):
        """cs＝door_cstop.CStop 物件（參數已備好）；mod＝door_cstop 模組（停法常數）。"""
        self.L = lib(); self.cs = cs; XO, W = cs.XO, cs.W; p = self.p = Par(); fc = W.FC
        assert [st[4] for st in fc.steps] == list(range(9)) and all(st[3] != 'prismatic' for st in fc.steps[3:])
        for n, (O, k, ax, jt, i) in enumerate(fc.steps):
            _put(p.O[n], O); _put(p.k[n], k); _put(p.ax[n], ax); p.pri[n] = int(jt == 'prismatic')
        _put(p.tail, fc.tail); g = cs.grav
        _put(p.ck, [(g.m[g.att == k][:, None] * g.cl[g.att == k]).sum(axis=0) if np.any(g.att == k) else np.zeros(3) for k in range(6)]); _put(p.Mk, g.Mk); _put(p.Msuf, g.Msuf); _put(p.gvec, XO.BM.GRAV)
        _put(p.T_WE, cs.T_WH_bind @ cs.T_HE); p.phi_bind = cs.phi_bind; _put(p.off0, cs.off0); _put(p.G0, cs.G0); p.kp = cs.kp; _put(p.tau, np.broadcast_to(cs.tau, (6,)))
        for f, v in (('lim_lo', cs.lim_lo), ('lim_hi', cs.lim_hi), ('q_lo', cs.q_lo), ('q_hi', cs.q_hi)):
            _put(getattr(p, f), v)
        _put(p.WM, W.WM); _put(p.A_BASE, cs.B.A_BASE); _put(p.HOLD_V, mod.HOLD_V); SS = XO.STOP_STILL
        p.PHYS, p.DT, p.T_STOP, p.K_HOLD, p.HOLD_DEAD, p.ARM_CMD_SETTLE = XO.PHYS, XO.DT, mod.T_STOP, mod.K_HOLD, mod.HOLD_DEAD, mod.ARM_CMD_SETTLE
        p.va, p.A_ARM, p.W_LIM, p.SIG_FLOOR = cs.va, float(cs.C0.A_ARM), W.W_LIM, W.SIG_FLOOR; p.ff_on = int(bool(cs.fric_ff)); p.ff_tau = float(cs.fric_ff or 0.0); p.ff_V0 = cs.FF.V0
        p.still_arm, p.still_base, p.still_yaw, p.still_door = SS['arm_rps'], SS['base_mps'], SS['yaw_rps'], SS['door_rps']; p.h = cs.h
        p.NPH, p.D_STEPS, p.need, p.acc_blend, p.base_ramp = XO.NPH, XO.D_STEPS, int(np.ceil(SS['hold_s'] / XO.DT - 1e-9)), int(bool(mod.ACC_BLEND)), int(bool(XO.BASE_RAMP))
        assert abs(cs.cfg.arm_model.phys_dt - XO.PHYS) < 1e-12 and mod.DEF.D_STEPS == XO.D_STEPS

    def sim(self, st, max_ticks=80):
        """同 CStop.sim 的回傳；cs._cl、cs._tr 一併設定。格式不合 ⇒ None（呼叫端用 Python 版）。"""
        cs, p = self.cs, self.p; a = lambda v, n: np.ascontiguousarray(np.asarray(v, float)).reshape(n)
        pipe = np.array([np.asarray(u, float) for u in st['pipe']], float)
        if pipe.shape != (p.D_STEPS, 9):
            return None
        dl = np.zeros(6) if st.get('pr_delta') is None else a(st['pr_delta'], 6); cs.set_delta(dl)
        _put(p.al, np.broadcast_to(np.asarray(cs.cfg.arm_model.alpha, float), (6,))); _put(p.bias, cs.cfg.arm_model.bias); Xd = np.ascontiguousarray(cs.Xd); p.nref = len(Xd); p.h = cs.h
        hold = int(st.get('hold', 0)); NPH = int(p.NPH); X = np.empty((max_ticks + 1, 10)); rec = np.empty((max_ticks * NPH, 9)); props = np.empty((max_ticks, 3)); tr = np.empty((max_ticks, 6)); cl = np.zeros(2); fail = np.zeros(13); info = (C.c_long * 4)()
        q, s, up, seed = a(st['q'], 9), a(st['s'], 6), a(st['u_prev'], 9), a(st['seed'], 6); bh = None if st.get('base_hold') is None else a(st['base_hold'], 3); uf = np.zeros(9) if hold <= 0 else a(st['u_first'], 9)
        ok = self.L.cstop_sim(C.byref(p), _p(Xd), _p(q), _p(s), _p(pipe), _p(up), float(st['sigma']), float(st['g']), _p(seed), hold, float(st['se_end']), _p(bh), _p(dl), _p(uf), float(st.get('se_first') or 0.0) if hold > 0 else 0.0, int(max_ticks),
                              _p(X), _p(rec), _p(props), _p(tr), _p(cl), info, _p(fail))
        rc, nt, nx, ntr = (int(v) for v in info)
        if rc == 99:
            return None
        cs._cl = [float(cl[0]), float(cl[1])]; cs._tr = [(int(t[0]), round(float(t[1]), 2), round(float(t[2]), 2), round(float(t[3]), 3), round(float(t[4]), 4), round(float(t[5]), 3)) for t in tr[:ntr]]
        if ok:
            r_ = bool(st.get('rec')); m = nt * NPH
            return dict(ok=True, why=None, n_ticks=nt, X=X[:nx].copy(), out=[(rec[i, :6].copy(), rec[i, 6:].copy()) for i in range(m)] if r_ else None, props=[props[i].copy() for i in range(nt)] if r_ else None)
        why = WHY[rc]
        if rc == 3:                                                    # 同 Python 版的取證字串
            ua, u0 = fail[1:7], fail[7:13]; da = np.abs(ua - u0) / float(p.DT); j = int(np.argmax(da))
            why = 'arm_acc|j=%d|v=%.3f|lim=%.3f|ua=%s|u_prev=%s' % (j, float(da[j]), float(p.A_ARM), [round(float(x), 4) for x in ua], [round(float(x), 4) for x in u0])
        return dict(ok=False, why=why, n_ticks=nt, X=X[:nx].copy())
