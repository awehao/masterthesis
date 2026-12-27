#!/usr/bin/env python3
"""door_wbopt.clear_door 的等值快速版（MotM 開門第一包（5）：開門規劃 89% 時間、控制拍停止掃掠都花在這個函式）。
判準、幾何、點雲、門扇轉角、手指張開量、豁免規則與輸出欄位完全相同；只改計算順序（同 door_clear_fast 的作法）：
  每個連桿點雲的包圍球給出各配對距離的下界（方盒符號距離、到橫桿距離都是 1-Lipschitz），依下界排序，下界不小於目前最小值的配對不必細算 ⇒ 最小值不變。
  自碰撞同 door_clear_fast（KD 樹＋包圍球下界）。底盤項與原式相同（便宜）。
等值性由 door_clear_door_fast_check.py 對原函式逐構型比對（不是假設）。"""
import numpy as np

import door_wbopt as WB
import door_clear_fast as FAST

DOC, PG, K = WB.DOC, WB.PG, WB.K
TOOL = WB.TOOL
_C, _R = FAST._C, FAST._R

import os as _os
SELF_REUSE = _os.environ.get('CF_SELF_REUSE', '0') == '1'
REUSE_RHO, REUSE_TOL = 0.8, 0.001
_SC = {}
CLEAR_C = _os.environ.get('CLEAR_C', '0') == '1'                    # 12/27：1＝用 C 版（clear_c.c；同式、差在浮點捨入，17 倍快）；編不出來自動用回本檔的 Python 版


def c_impl():
    if not CLEAR_C:
        return None
    import sys as _sys
    import door_clear_c as _CC
    return _CC.get(_sys.modules[__name__])


def reuse_bound(key, qa, fq):
    """即時化（11/20）：自碰撞／離盒距離只跟手臂關節角與手指開度有關（與底盤無關）。手臂各點位移 ≤ REUSE_RHO·Σ|Δq|＋Σ|Δ手指|（REUSE_RHO 0.8 m ≥ 手臂最遠點到任一關節軸），
    兩點相對距離變化 ≤ 2δ ⇒ 新值 ≥ 舊值 − 2δ。2δ ≤ REUSE_TOL 且保守值仍 ≥ 自碰撞門檻時回傳保守下界（判定與精算相同；紀錄最小值至多低 1 mm），否則回 None（照常精算）。"""
    if not SELF_REUSE:
        return None
    c = _SC.get(key)
    if c is None:
        return None
    fqv = np.atleast_1d(np.asarray(fq if fq is not None else 0.0, float))
    if fqv.shape != c[1].shape:
        return None
    d2 = 2.0 * (REUSE_RHO * float(np.abs(qa - c[0]).sum()) + float(np.abs(fqv - c[1]).sum()))
    if d2 > REUSE_TOL:
        return None
    v = c[2] - d2
    return v if v >= float(WB.THR['self']) else None


def reuse_store(key, qa, fq, v):
    if SELF_REUSE:
        _SC[key] = (np.asarray(qa, float).copy(), np.atleast_1d(np.asarray(fq if fq is not None else 0.0, float)).copy(), float(v))


def fk_all(qf, names):
    """所有指定連桿的世界變換：沿父連桿遞迴、每個關節只算一次（與 K.fk 的連乘順序相同）。"""
    memo = {}

    def go(link):
        if link in memo:
            return memo[link]
        jn = K.parent_of.get(link)
        if jn is None:
            T = np.eye(4)
        else:
            j = K.joints[jn]
            T = go(j.parent) @ j.transform(K._q_of(jn, qf))
        memo[link] = T
        return T
    return {n: go(n) for n in names}


def _lb_boxes(C, shapes):
    """(L,3) 包圍球中心對 S 個方盒的符號距離（與 box_dist 同式），一次算完。"""
    Cs = np.array([sh[1] for sh in shapes]); Rs = np.array([sh[2] for sh in shapes]); Hs = np.array([sh[3] for sh in shapes])
    Lc = np.einsum('lsj,sjk->lsk', C[:, None, :] - Cs[None], Rs)
    dd = np.abs(Lc) - Hs[None]
    return np.linalg.norm(np.maximum(dd, 0), axis=2) + np.minimum(dd.max(axis=2), 0)


def _self_clear(T, pts):
    pairs = FAST._pairs()
    Cw = {n: T[n][:3, :3] @ _C[n] + T[n][:3, 3] for n in T}
    lb = sorted((float(np.linalg.norm(Cw[x] - Cw[y])) - _R[x] - _R[y], x, y) for x, y in pairs)
    sc = np.inf
    for b, x, y in lb:
        if b >= sc:
            break
        if x not in FAST._TREE:
            FAST._TREE[x] = FAST.cKDTree(DOC.CL[x])
        Py = (pts(y) - T[x][:3, 3]) @ T[x][:3, :3]
        sc = min(sc, float(FAST._TREE[x].query(Py, k=1, distance_upper_bound=sc)[0].min()))
    return sc


_NEAR = {}


def _near(sh, qf):
    """同 [s for s in sh if box_dist([[x, y, c_z]], c, R, hs) < 1.6]，一次向量化（即時化 11/20：原本每個靜態方盒一次呼叫）。"""
    k = id(sh)
    if k not in _NEAR:
        _NEAR[k] = (np.array([s_[1] for s_ in sh]), np.array([s_[2] for s_ in sh]), np.array([s_[3] for s_ in sh]))
    Cs, Rs, Hs = _NEAR[k]
    P = np.stack([np.full(len(sh), float(qf[0])), np.full(len(sh), float(qf[1])), Cs[:, 2]], axis=1)
    L = np.einsum('sj,sjk->sk', P - Cs, Rs)
    d = np.abs(L) - Hs
    dd = np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)
    return [s_ for s_, v in zip(sh, dd) if v < 1.6]


def clear_door_fast(x, T_WH0):
    qf, phi = np.asarray(x[:9], float), float(x[9])
    fq = WB.FINGER_Q
    g = c_impl()
    if g is not None:
        sc = reuse_bound('self', qf[3:9], fq)
        r = g.clear(x, T_WH0, fq, do_self=sc is None)
        if r is not None:
            if sc is None:
                reuse_store('self', qf[3:9], fq, r['self'])
            else:
                r['self'] = sc
            return r
    sh, leaf = WB._static()
    Rp = WB.Rz4(-phi)[:3, :3]
    leaf_p = (leaf[0], Rp @ leaf[1], Rp, leaf[3])
    T_WH = WB.handle_pose(T_WH0, phi)
    posts, bar = PG.handle_shapes(T_WH)
    near = _near(sh, qf)
    pairs = FAST._pairs()
    names = sorted(set(DOC.ARM_LINKS) | {n for p in pairs for n in p})
    T = fk_all(qf, names)
    # 手指沿滑動軸平移（同原式：P＋(±1)·fq·T[:3,1]）——整個剛體平移，等價於改連桿原點
    # r2（Codex 20261113_144548）：FINGER_Q 可為 (指1, 指2) 兩指各自實測開度；純量與 r1 逐值相同
    for n in DOC.FINGERS:
        fqn = (fq[0] if n.endswith('1') else fq[1]) if isinstance(fq, (tuple, list)) else fq
        if n in T and fqn:
            T[n] = T[n].copy()
            T[n][:3, 3] += (1.0 if n.endswith('1') else -1.0) * fqn * T[n][:3, 1]
    W_ = {}

    def pts(n):
        if n not in W_:
            W_[n] = (T[n][:3, :3] @ DOC.CL[n].T).T + T[n][:3, 3]
        return W_[n]
    Cw = {n: T[n][:3, :3] @ _C[n] + T[n][:3, 3] for n in DOC.ARM_LINKS}
    cand = []
    shapes = [leaf_p] + near + posts
    C = np.array([Cw[n] for n in DOC.ARM_LINKS])
    LB = _lb_boxes(C, shapes)
    for i, n in enumerate(DOC.ARM_LINKS):
        for j, (name, c, R, hs) in enumerate(shapes):
            cand.append((float(LB[i, j]) - _R[n], n, name, (c, R, hs)))
        if n not in TOOL:
            cand.append((float(PG.bar_dist(C[i][None, :], bar)[0]) - _R[n], n, 'bar', None))
    cand.sort(key=lambda z: z[0])
    env, who = np.inf, None
    for b, n, name, g in cand:
        if b >= env:
            break
        d = float(PG.bar_dist(pts(n), bar).min()) if g is None else float(DOC.box_dist(pts(n), *g).min())
        if d < env:
            env, who = d, f'{n}|{name}'
    shell = float(PG.bar_dist(pts('uflite_gripper_link'), bar).min())
    bc, bwho = min((float(DOC.box_dist(np.array([[qf[0], qf[1], c[2]]]), c, R, hs)[0]) - DOC.RB, name) for name, c, R, hs in [leaf_p] + near if WB.base_level(c, R, hs))
    # 自碰撞：原式用 FAST.clear_full(qf, T_WH, finger_q=FINGER_Q)['self']——其手指同樣沿 y 平移 finger_q
    sc = reuse_bound('self', qf[3:9], fq)
    if sc is None:
        sc = _self_clear({n: T[n] for n in names}, pts)
        reuse_store('self', qf[3:9], fq, sc)
    return dict(env=env, base=bc, self=sc, shell_bar=shell, who=dict(env=who, base=bwho))


def clear_door_fast_multi(x, T_WH0, fqs):
    """CLOSE 段等多組手指開度：逐組與 clear_door_fast（FINGER_Q＝該組）同式計算後各項取最小（who 取第一組，同抓持控制器原本兩工作合併的規則）。
    只共用與手指開度無關的部分（正向運動學、門扇／立柱／橫桿幾何、非手指連桿的世界點雲），每組的剪枝與距離計算各自獨立 ⇒ 與逐組呼叫逐值相同。"""
    g = c_impl()
    if g is not None:
        rs = [g.clear(x, T_WH0, fq) for fq in fqs]
        if all(r is not None for r in rs):
            out = rs[0]
            for r in rs[1:]:
                out = {k: (min(out[k], r[k]) if k != 'who' else out[k]) for k in out}
            return out
    qf, phi = np.asarray(x[:9], float), float(x[9])
    sh, leaf = WB._static()
    Rp = WB.Rz4(-phi)[:3, :3]
    leaf_p = (leaf[0], Rp @ leaf[1], Rp, leaf[3])
    T_WH = WB.handle_pose(T_WH0, phi)
    posts, bar = PG.handle_shapes(T_WH)
    near = [s for s in sh if float(DOC.box_dist(np.array([[qf[0], qf[1], s[1][2]]]), s[1], s[2], s[3])[0]) < 1.6]
    pairs = FAST._pairs()
    names = sorted(set(DOC.ARM_LINKS) | {n for p in pairs for n in p})
    T0 = fk_all(qf, names)
    shapes = [leaf_p] + near + posts
    bc, bwho = min((float(DOC.box_dist(np.array([[qf[0], qf[1], c[2]]]), c, R, hs)[0]) - DOC.RB, name) for name, c, R, hs in [leaf_p] + near if WB.base_level(c, R, hs))
    W_sh = {}
    out = None
    for fq in fqs:
        T = dict(T0)
        for n in DOC.FINGERS:
            fqn = (fq[0] if n.endswith('1') else fq[1]) if isinstance(fq, (tuple, list)) else fq
            if n in T and fqn:
                T[n] = T[n].copy()
                T[n][:3, 3] += (1.0 if n.endswith('1') else -1.0) * fqn * T[n][:3, 1]
        W_ = {}

        def pts(n, T=T, W_=W_):
            cache = W_ if n in DOC.FINGERS else W_sh
            if n not in cache:
                cache[n] = (T[n][:3, :3] @ DOC.CL[n].T).T + T[n][:3, 3]
            return cache[n]
        Cw = {n: T[n][:3, :3] @ _C[n] + T[n][:3, 3] for n in DOC.ARM_LINKS}
        C = np.array([Cw[n] for n in DOC.ARM_LINKS])
        LB = _lb_boxes(C, shapes)
        cand = []
        for i, n in enumerate(DOC.ARM_LINKS):
            for j, (name, c, R, hs) in enumerate(shapes):
                cand.append((float(LB[i, j]) - _R[n], n, name, (c, R, hs)))
            if n not in TOOL:
                cand.append((float(PG.bar_dist(C[i][None, :], bar)[0]) - _R[n], n, 'bar', None))
        cand.sort(key=lambda z: z[0])
        env, who = np.inf, None
        for b, n, name, g in cand:
            if b >= env:
                break
            d = float(PG.bar_dist(pts(n), bar).min()) if g is None else float(DOC.box_dist(pts(n), *g).min())
            if d < env:
                env, who = d, f'{n}|{name}'
        shell = float(PG.bar_dist(pts('uflite_gripper_link'), bar).min())
        sc = _self_clear({n: T[n] for n in names}, pts)
        r = dict(env=env, base=bc, self=sc, shell_bar=shell, who=dict(env=who, base=bwho))
        out = r if out is None else {k: (min(out[k], r[k]) if k != 'who' else out[k]) for k in out}
    return out


c_impl()                                                              # 載入時就編譯、備好（不要拖到控制拍裡才做）
