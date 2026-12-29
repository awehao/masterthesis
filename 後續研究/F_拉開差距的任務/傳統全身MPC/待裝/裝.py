"""傳統 MPC 對手用的開關（預設關＝原行為）：WB_EULER=ZYX|XYZ|ZYZ ⇒ 夾爪姿態誤差改用三個角度相減（傳統寫法），Jacobian 乘上「角速度→三個角度變化率」的矩陣。
只動全身 MPC 裡夾爪姿態那三列；求解器、權重、限制、避障、參考都不變。用法：裝.py <evaluation 資料夾> <輸出資料夾>"""
import sys, os
A,B=sys.argv[1:3]; f='gmpc_wb_ramp.py'; s=open(os.path.join(A,f)).read()
def sub(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:90]); s=s.replace(a,b)
sub("def _pose_jac(X_ref, e, h=1e-7):\n",'''WB_EULER = os.environ.get('WB_EULER', '')                                 # 12/30 傳統 MPC 對手（預設空＝關）：夾爪姿態誤差用三個角度（ZYX／XYZ／ZYZ，繞自身軸）相減


def _eul_batch(R, kind):
    """旋轉矩陣 (M,3,3) → 三個角度 (M,3)。"""
    if kind == 'ZYX':
        return np.stack([np.arctan2(R[:, 1, 0], R[:, 0, 0]), np.arcsin(np.clip(-R[:, 2, 0], -1.0, 1.0)), np.arctan2(R[:, 2, 1], R[:, 2, 2])], axis=1)
    if kind == 'XYZ':
        return np.stack([np.arctan2(-R[:, 1, 2], R[:, 2, 2]), np.arcsin(np.clip(R[:, 0, 2], -1.0, 1.0)), np.arctan2(-R[:, 0, 1], R[:, 0, 0])], axis=1)
    if kind == 'ZYZ':
        return np.stack([np.arctan2(R[:, 1, 2], R[:, 0, 2]), np.arccos(np.clip(R[:, 2, 2], -1.0, 1.0)), np.arctan2(R[:, 2, 1], -R[:, 2, 0])], axis=1)
    raise ValueError(f'WB_EULER={kind!r}')


def _eul_err_batch(Rc, Rd, kind):
    """回 (三個角度的差 (M,3)，取 ±π)、(世界角速度→三個角度變化率的矩陣 (M,3,3))。靠近失效方向時矩陣會變得很大，這就是這種寫法的缺點，不另外處理（只擋除以零）。"""
    a, d = _eul_batch(Rc, kind), _eul_batch(Rd, kind)
    e = (d - a + math.pi) % (2.0 * math.pi) - math.pi
    M = len(a); ax = {'X': np.array([1.0, 0, 0]), 'Y': np.array([0, 1.0, 0]), 'Z': np.array([0, 0, 1.0])}
    def rot(c, t):
        o, z, C, S = np.ones(M), np.zeros(M), np.cos(t), np.sin(t)
        r = {'X': [o, z, z, z, C, -S, z, S, C], 'Y': [C, z, S, z, o, z, -S, z, C], 'Z': [C, -S, z, S, C, z, z, z, o]}[c]
        return np.stack(r, axis=1).reshape(M, 3, 3)
    W1 = np.tile(ax[kind[0]], (M, 1)); R1 = rot(kind[0], a[:, 0]); W2 = R1 @ ax[kind[1]]; W3 = (R1 @ rot(kind[1], a[:, 1])) @ ax[kind[2]]   # ω＝[W1 W2 W3]·角度變化率
    G = np.stack([W1, W2, W3], axis=2); det = np.linalg.det(G); k = np.abs(det) < 1e-6; G[k] += 1e-6 * np.eye(3)
    return e, np.linalg.inv(G)


def _pose_jac(X_ref, e, h=1e-7):
''')
sub("                LL_ = np.zeros((N, 6, nz + n_arm))\n","                if WB_EULER:\n                    EK_[:, 3:], Gi_ = _eul_err_batch(Tc_[:, :3, :3], Td_[:, :3, :3], WB_EULER); J_ = J_.copy(); J_[:, 3:] = Gi_ @ J_[:, 3:]\n                LL_ = np.zeros((N, 6, nz + n_arm))\n")
sub("                L = np.zeros((6, nz + n_arm))\n                if not rel_base:\n","                if WB_EULER:\n                    e_, Gi_ = _eul_err_batch(Tc[None, :3, :3], Td[None, :3, :3], WB_EULER); ek[3:] = e_[0]; J = J.copy(); J[3:] = Gi_[0] @ J[3:]\n                L = np.zeros((6, nz + n_arm))\n                if not rel_base:\n")
if '\nimport os\n' not in s: raise SystemExit('沒有 import os')
p=os.path.join(B,f); compile(s,p,'exec'); open(p,'w').write(s)
