"""淨空核對 C 版的接口（12/27；door_clear_door_fast／rear_bin／door_exit_ctrl 用，CLEAR_C=1 才啟用）。
每一步都要核對煞停路線上約 22 個點離家具、門、把手、自己、收納盒多遠；純 Python 一點 2–3 ms，是伸手、放盒、收臂、開門算不完 50 ms 的主因。
clear_c.c 用同一份點雲、同一份方盒、同一套豁免規則，只差浮點捨入（核對：cmp_clear.py）。
編不出來、形狀數太多、輸入不是有限數 ⇒ 回 None，呼叫端照用 Python 版。"""
import ctypes as C
import hashlib
import math
import os
import subprocess
import tempfile

import numpy as np

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'clear_c.c')
FLAGS = ['-O3', '-march=native', '-ffinite-math-only', '-fno-signed-zeros', '-fno-math-errno', '-fPIC', '-shared']
ML, MP, MG, MS, MJ = 16, 960, 48, 128, 32
D, L_ = C.c_double, C.c_long
P = C.c_void_p                                                        # 指標一律傳整數位址：ndarray.ctypes.data_as() 每次都留下循環參照，1000 次 4000 個垃圾 ⇒ Python 整批回收變頻繁，一次停 50–100 ms（12/27）
_G = None


def _a(x):
    return x.ctypes.data


class Geo(C.Structure):
    _fields_ = [('nl', L_), ('nj', L_), ('narm', L_), ('npair', L_), ('ibase', L_), ('ishell', L_), ('ifb', L_ * 2),
                ('jpar', L_ * MJ), ('jdof', L_ * MJ), ('jtype', L_ * MJ), ('jO', D * 16 * MJ), ('jk', D * 3 * MJ), ('jax', D * 3 * MJ), ('ljoint', L_ * ML),
                ('n', L_ * ML), ('ng', L_ * ML), ('g0', L_ * (MG + 1) * ML), ('tool', L_ * ML), ('finger', L_ * ML),
                ('P', D * MP * 3 * ML), ('C', D * 3 * ML), ('R', D * ML), ('gc', D * 3 * MG * ML), ('gr', D * MG * ML),
                ('arm', L_ * ML), ('pair', L_ * 2 * (ML * ML)), ('post_u', D * 4), ('post_h', D * 3), ('post_off', D), ('bar_hl', D), ('bar_r', D), ('RB', D), ('top_z', D), ('npost', L_)]


def _lib():
    """編譯（檔名帶原始碼、參數、處理器型號的雜湊：硬碟會換電腦用，-march=native 的檔不能共用）。"""
    src = open(SRC, 'rb').read()
    cpu = [x for x in open('/proc/cpuinfo') if x.startswith(('model name', 'flags', 'CPU part', 'Features'))][:2]
    d = os.path.join(os.path.expanduser('~'), '.cache', 'masterthesis')
    os.makedirs(d, exist_ok=True)
    so = os.path.join(d, 'clear_c_%s.so' % hashlib.sha256(src + repr((FLAGS, cpu)).encode()).hexdigest()[:16])
    if not os.path.exists(so):
        fd, tmp = tempfile.mkstemp(suffix='.so', dir=d)
        os.close(fd)
        subprocess.run(['gcc'] + FLAGS + ['-o', tmp, SRC, '-lm'], check=True, capture_output=True, timeout=60)
        os.replace(tmp, so)
    L = C.CDLL(so)
    G = C.POINTER(Geo)
    L.clear_one.argtypes = [G, P, P, D, P, P, C.c_void_p, C.c_void_p, L_, P, L_, C.c_int, P, C.POINTER(L_)]
    L.clear_one.restype = C.c_int
    L.bin_one.argtypes = [G, P, P, D, P, C.POINTER(L_)]
    L.bin_one.restype = C.c_int
    L.finger_bar.argtypes = [G, P, P, D, P]
    L.finger_bar.restype = D
    L.geo_size.restype = L_
    if L.geo_size() != C.sizeof(Geo):
        raise RuntimeError('Geo size')
    return L


def _split(X, m=28):
    """點雲分小群：沿最寬的方向從中間切開，直到每群 ≤ m 點。"""
    if len(X) <= m:
        return [X]
    k = int(np.argmax(X.max(axis=0) - X.min(axis=0)))
    o = np.argsort(X[:, k], kind='stable')
    h = len(X) // 2
    return _split(X[o[:h]], m) + _split(X[o[h:]], m)


class ClearC:
    def __init__(self, F):
        """F＝door_clear_door_fast 模組。"""
        self.F, self.L = F, _lib()
        WB, DOC, PG, K = F.WB, F.DOC, F.PG, F.K
        FAST = F.FAST
        pairs = FAST._pairs()
        self.names = sorted(set(DOC.ARM_LINKS) | {n for p in pairs for n in p})
        ix = {n: i for i, n in enumerate(self.names)}
        g = self.g = Geo()
        js, order = {}, []

        def add(link):
            jn = K.parent_of.get(link)
            if jn is None:
                return -1
            if jn not in js:
                p = add(K.joints[jn].parent)
                js[jn] = len(order)
                order.append((jn, p))
            return js[jn]
        for n in self.names:
            g.ljoint[ix[n]] = add(n)
        assert len(order) <= MJ and len(self.names) <= ML
        for i, (jn, p) in enumerate(order):
            j = K.joints[jn]
            g.jpar[i] = p
            g.jdof[i] = K.dof_names.index(jn) if jn in K.dof_names else -1
            g.jtype[i] = 1 if j.jtype == 'prismatic' else 2 if j.jtype in ('revolute', 'continuous') else 0
            O = np.eye(4)
            O[:3, :3], O[:3, 3] = j.origin_rot, j.origin_xyz
            g.jO[i][:] = O.ravel().tolist()
            g.jax[i][:] = [float(v) for v in j.axis]
            g.jk[i][:] = [float(v) for v in np.asarray(j.axis, float) / np.linalg.norm(j.axis)]
        for n in self.names:
            i = ix[n]
            X = np.asarray(DOC.CL[n], float)
            assert len(X) <= MP
            gs = _split(X)
            assert len(gs) <= MG
            c0 = 0
            g.g0[i][0] = 0
            for k, Y in enumerate(gs):
                c = 0.5 * (Y.min(axis=0) + Y.max(axis=0))
                g.gc[i][k][:] = c.tolist()
                g.gr[i][k] = float(np.linalg.norm(Y - c, axis=1).max()) + 1e-12
                c0 += len(Y)
                g.g0[i][k + 1] = c0
            Z = np.vstack(gs)
            np.ctypeslib.as_array(g.P[i])[:, :len(Z)] = Z.T
            g.n[i], g.ng[i] = len(Z), len(gs)
            g.C[i][:] = FAST._C[n].tolist()
            g.R[i] = FAST._R[n]
            g.tool[i] = int(n in F.TOOL)
            g.finger[i] = (1 if n.endswith('1') else -1) if n in DOC.FINGERS else 0
        g.nl, g.nj, g.narm, g.npair = len(self.names), len(order), len(DOC.ARM_LINKS), len(pairs)
        for k, n in enumerate(DOC.ARM_LINKS):
            g.arm[k] = ix[n]
        for k, (a, b) in enumerate(pairs):
            g.pair[k][:] = [ix[a], ix[b]]
        g.ishell = ix['uflite_gripper_link']
        g.ifb[:] = [ix['uflite_finger1'], ix['uflite_finger2']]
        H = PG.V3['handle']
        su, sn, sz = H['posts']['size']
        g.npost = len(H['posts']['along_u'])
        assert g.npost <= 4
        for k, du in enumerate(H['posts']['along_u']):
            g.post_u[k] = float(du)
        g.post_h[:] = [su / 2, sn / 2, sz / 2]
        g.post_off = H['standoff'] - sn / 2
        g.bar_hl, g.bar_r, g.RB, g.top_z = H['bar']['length'] / 2, H['bar']['radius'], float(DOC.RB), float(WB.BASE_TOP_Z)
        self.gp = C.byref(g)
        self.o, self.w = (D * 4)(), (L_ * 3)()
        self._sh = self._leaf = None
        self.stats = dict(n=0, back=0)

    def _shapes(self, sh, leaf):
        """靜態方盒轉成陣列；換了一份（抽屜開度或位姿變）才重轉。留著原物件，記憶體位址不會被別份重用。"""
        if sh is not self._sh or leaf is not self._leaf:
            WB = self.F.WB
            if len(sh) > MS:
                raise RuntimeError('too many shapes')
            row = lambda s: np.r_[np.asarray(s[1], float), np.asarray(s[2], float).ravel(), np.asarray(s[3], float)]   # noqa: E731
            self.A = np.array([row(s) for s in sh])
            self.lv = np.array([WB.base_level(s[1], s[2], s[3]) for s in sh], np.uint8)
            nm = sorted({s[0] for s in sh} | {leaf[0]})
            self.rk = np.array([nm.index(s[0]) for s in sh], np.int64)
            self.lrk, self.lf = nm.index(leaf[0]), row(leaf)
            self.pA, self.plf = _a(self.A), _a(self.lf)
            self.plv, self.prk = self.lv.ctypes.data, self.rk.ctypes.data
            self.snames = [leaf[0]] + [s[0] for s in sh]
            self._sh, self._leaf = sh, leaf

    def clear(self, x, T_WH0, fq, do_self=True):
        """回 dict（同 clear_door_fast；do_self=False 時 self＝None），不能用時回 None。"""
        x = np.ascontiguousarray(x, float)[:10]
        T0 = np.ascontiguousarray(T_WH0, float)
        f2 = (float(fq[0]), float(fq[1])) if isinstance(fq, (tuple, list)) else (float(fq or 0.0),) * 2
        if not math.isfinite(float(x.sum()) + float(T0.sum()) + f2[0] + f2[1]):
            self.stats['back'] += 1
            return None
        self._shapes(*self.F.WB._static())
        r = self.L.clear_one(self.gp, _a(x), _a(T0), float(self.F.WB.PHI0), (D * 2)(*f2), self.pA, self.plv, self.prk, len(self.A), self.plf, self.lrk, int(do_self), self.o, self.w)
        if r != 0:
            self.stats['back'] += 1
            return None
        self.stats['n'] += 1
        o, w = self.o, self.w
        s = 'bar' if w[1] == -100 else 'post%d' % (-1 - w[1]) if w[1] < 0 else self.snames[w[1]]
        return dict(env=o[0], base=o[1], self=o[2] if do_self else None, shell_bar=o[3], who=dict(env='%s|%s' % (self.names[w[0]], s), base=self.snames[w[2]]))

    def bin_dist(self, qf, c, R, hs, cap):
        qf = np.ascontiguousarray(qf, float)[:9]
        b = np.r_[np.asarray(c, float), np.asarray(R, float).ravel(), np.asarray(hs, float)]
        if not math.isfinite(float(qf.sum())):
            return None
        self.L.bin_one(self.gp, _a(qf), _a(b), min(float(cap), 1e299), self.o, self.w)
        return self.o[0], self.names[self.w[0]]

    def finger_bar(self, q9, phi, T_WH_bind, fq):
        x = np.r_[np.asarray(q9, float)[:9], float(phi)]
        T0 = np.ascontiguousarray(T_WH_bind, float)
        f2 = (float(fq[0]), float(fq[1])) if isinstance(fq, (tuple, list)) else (float(fq),) * 2
        if not math.isfinite(float(x.sum()) + float(T0.sum()) + f2[0] + f2[1]):
            return None
        return float(self.L.finger_bar(self.gp, _a(x), _a(T0), float(self.F.WB.PHI0), (D * 2)(*f2)))


def get(F):
    """共用一份；建立失敗（沒有 gcc 等）⇒ 記下原因、之後都回 None。"""
    global _G
    if _G is None:
        try:
            _G = ClearC(F)
        except Exception as e:                                        # noqa: BLE001
            print('[clear_c] 用不了，照用 Python 版：%r' % (e,), flush=True)
            _G = False
    return _G or None
