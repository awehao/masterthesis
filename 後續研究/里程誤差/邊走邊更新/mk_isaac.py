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
            qc = q if ODO is None else np.r_[ODO.step(q[:3], DT, released, t), q[3:]]   # 控制端拿到的底盤位置（里程誤差關著＝真值）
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
compile(s,f,'exec'); open(f,'w',encoding='utf-8').write(s); print('isaac ok')
