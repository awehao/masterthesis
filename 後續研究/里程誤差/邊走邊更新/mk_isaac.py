# Isaac 世界副本：里程誤差（控制端拿到的底盤位置）＋圓柱量測多兩欄（哪一台相機、離多遠）＋抽屜把手量測多一欄（看到多長的桿）。用法 mk_isaac.py <輸出檔>
import sys
f=sys.argv[1]; s=open('/home/howardchen/masterthesis/evaluation/isaac_m8_house_d2.py',encoding='utf-8').read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a[:110]); s=s.replace(a,b)
a="SELFTEST = os.environ.get('D2_SELFTEST', '0') == '1'"; assert s.count(a)==1; i=s.index(a)
s=s[:i]+"import odo_err as _ODE                                               # noqa: E402  12/27 里程誤差（D2_ODO_ERR；空＝關＝原行為）\nODO = _ODE.from_env()\n"+s[i:]
rep("""        T_fk = K.fk(hp['q'], W0.OPT)
        return dict(t_obs=float(t_r) - T0, dep=dep[:, :, 0] if dep.ndim == 3 else dep, rgb=rgba[:, :, :3].astype(np.uint8), T_cam=T_fk, q=hp['q'], rf=rf,
                    fk_vs_render_m=float(np.linalg.norm(T_fk[:3, 3] - hp['T_render'][:3, 3])),""",
"""        T_fk = K.fk(hp['q'], W0.OPT); T_fw_ = T_fk if ODO is None else K.fk(hp['qt'], W0.OPT)   # 里程誤差開著：相機位姿照控制端以為的底盤算；跟算圖位姿的核對用真值
        return dict(t_obs=float(t_r) - T0, dep=dep[:, :, 0] if dep.ndim == 3 else dep, rgb=rgba[:, :, :3].astype(np.uint8), T_cam=T_fk, q=hp['q'], rf=rf,
                    fk_vs_render_m=float(np.linalg.norm(T_fw_[:3, 3] - hp['T_render'][:3, 3])),""")
rep("""        T_fk = T3(hp['q'][:3]) @ T_bcam
""","""        T_fk = T3(hp['q'][:3]) @ T_bcam; T_fw_ = T_fk if ODO is None else T3(hp['qt'][:3]) @ T_bcam
""")
rep("fk_vs_render_m=float(np.linalg.norm(T_fk[:3, 3] - hp['T_render_b'][:3, 3])),","fk_vs_render_m=float(np.linalg.norm(T_fw_[:3, 3] - hp['T_render_b'][:3, 3])),")
rep("""            q, jp = q9()
            cam_need_ =""","""            q, jp = q9()
            if ODO is not None:
                ODO.hold = bool((bound and not released) or dr_bound)   # 手抓著門把／抽屜把手：光達修正先不補
            qc = q if ODO is None else np.r_[ODO.step(q[:3], DT, released, t, **({'hand': K.fk(np.r_[0.0, 0.0, 0.0, q[3:9]], 'link_tcp')[:2, 3] if (bound and not released and not dr_bound) else None} if hasattr(ODO, 'scan') else {})), q[3:]]   # 控制端拿到的底盤位置（里程誤差關著＝真值）；手抓著門把 ⇒ 給手在車子座標的位置（用門把定位）
            cam_need_ =""")
rep("hist[int(round(t_sim / DT))] = dict(t_sim=t_sim, q=q.copy(), T_render=","hist[int(round(t_sim / DT))] = dict(t_sim=t_sim, q=qc.copy(), qt=q.copy() if ODO is not None else None, T_render=")
rep("node.p_d2.publish(Float64MultiArray(data=[float(n_now), float(t), *[float(x) for x in q], float(phi_now),","node.p_d2.publish(Float64MultiArray(data=[float(n_now), float(t), *[float(x) for x in qc], float(phi_now),")
rep("m.pose.pose.position.x, m.pose.pose.position.y = float(q[0]), float(q[1])","m.pose.pose.position.x, m.pose.pose.position.y = float(qc[0]), float(qc[1])")
rep("m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(q[2] / 2), math.sin(q[2] / 2)","m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(qc[2] / 2), math.sin(qc[2] / 2)")
rep("node.p_truth.publish(Float64MultiArray(data=[t, *[float(x) for x in q], ","node.p_truth.publish(Float64MultiArray(data=[t, *[float(x) for x in qc], ")
rep("*([float(v) for v in prel_] if prel_ is not None else [float('nan')] * 3), float(t), *yrel_]))",
    "*([float(v) for v in prel_] if prel_ is not None else [float('nan')] * 3), float(t), *(yrel_ or [float('nan')]),\n                                                               1.0 if f.get('src') == 'base' else 0.0, float('nan') if pc_ is None else float((np.linalg.inv(np.asarray(f['T_cam'], float)) @ np.r_[pc_, 1.0])[2])]))   # 第 12 欄相機（0 手腕、1 機身）、第 13 欄相機到物體的深度")
rep("*([float(h_['origin'][0]), float(h_['origin'][1]), float(h_['yaw'])] if h_.get('origin') is not None else [float('nan')] * 3)]))",
    "*([float(h_['origin'][0]), float(h_['origin'][1]), float(h_['yaw'])] if h_.get('origin') is not None else [float('nan')] * 3), float((h_.get('info') or {}).get('seen_len') or float('nan'))]))   # 第 10 欄：看到多長的桿（m）")
rep("    np.savez_compressed(os.path.join(a.out, 'log.npz'), L=R, cols=np.array(cols))\n","    np.savez_compressed(os.path.join(a.out, 'log.npz'), L=R, cols=np.array(cols))\n    if ODO is not None:\n        json.dump(ODO.dump(), open(os.path.join(a.out, 'odo.json'), 'w'))   # 里程誤差：每 5 步的真值與控制端位置\n")
# 12/27 雷射修正里程（D2_LASER_ODO=1，預設關）：每張掃描算一次真的走到哪，修正量平順地補進控制端看到的底盤位置
rep("                scans.append(np.r_[t, q[:3], r])","                scans.append(np.r_[t, q[:3], r])\n                if hasattr(ODO, 'scan'):\n                    ODO.scan(r, t)")
a="    try:\n        for k in range(n_steps):\n"; assert s.count(a)==1
s=s.replace(a,"    global ODO\n    ODO = ODO if _ODL is None else _ODL.wrap(ODO, SCAN_MIN, SCAN_INC)\n"+a)
rep("import odo_err as _ODE                                               #","_ODL = __import__('odo_laser') if os.environ.get('D2_LASER_ODO', '0') == '1' else None   # 12/27 雷射修正里程（D2_LASER_ODO；空＝關）\nimport odo_err as _ODE                                               #")
# 12/27 夾爪受力中止要連續 GRIP_F_STEPS 個 10 ms 都超過才算（預設 1＝原行為）；第 724 趟：圓柱已固定在手上、旁邊沒東西，接觸力在一個計算步裡 3 → 56 N ⇒ 中止。超過 5 倍門檻仍立即中止
rep("                elif post and cn_t > GRIP_F_ABORT_N:\n","                elif post and cn_t > GRIP_F_ABORT_N and grip_over_(cn_t):\n")
rep("SELFTEST = os.environ.get('D2_SELFTEST', '0') == '1'","""GRIP_F_STEPS, _GF = int(os.environ.get('GRIP_F_STEPS', '1')), dict(t=-1, n=0, log=[])


def grip_over_(f):
    \"\"\"夾爪受力超過門檻：連續幾步了；到 GRIP_F_STEPS（或超過 5 倍門檻）才回 True。每一次都記下來。\"\"\"
    k = _GF['step']
    _GF['n'] = _GF['n'] + 1 if k == _GF['t'] + 1 else 1
    _GF['t'] = k; _GF['log'].append([int(k), round(float(f), 2), _GF['n']])
    if GRIP_F_STEPS > 1:
        print('[grip_over] step %d %.1f N 連續 %d' % (k, f, _GF['n']), flush=True)
    return _GF['n'] >= GRIP_F_STEPS or f > 5 * GRIP_F_ABORT_N


SELFTEST = os.environ.get('D2_SELFTEST', '0') == '1'""")
rep("            cn_t, cwho, cn_b, cwho_b = contacts(split=True)\n","            cn_t, cwho, cn_b, cwho_b = contacts(split=True); _GF['step'] = k\n")
compile(s,f,'exec'); open(f,'w',encoding='utf-8').write(s); print('isaac ok')
