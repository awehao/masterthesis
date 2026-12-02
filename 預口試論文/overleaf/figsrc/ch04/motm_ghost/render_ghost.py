#!/usr/bin/env python3
"""論文疊影圖用的 Isaac 實錄擺位算圖（只擺位＋算圖，不跑物理任務、不跑控制）。
狀態取自同趟 Isaac 紀錄 log.npz／result.json，擺位方式同 evaluation/isaac_m8_house_d2_replay.py。
每個指定時刻在固定鏡頭下算兩張：full（全部可見）與 bg（隱藏機器人、門扇、抽屜活動件、圓柱、收納盒），
之後在 Isaac 外以 full−bg 取遮罩合成疊影圖。行人全程隱藏。
    ~/venvs/isaacsim-6.0.1/bin/python -u render_ghost.py --spec spec.json --out <dir>
"""
import argparse
import json
import math
import os
import sys

WS = '/home/howardchen/masterthesis'
EV = os.path.join(WS, 'evaluation')
sys.path.insert(0, EV)
sys.path.insert(0, os.path.join(WS, 'src', 'ammr_wholebody_mpc'))
ap = argparse.ArgumentParser()
ap.add_argument('--spec', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--only', default='', help='只算指定序列（逗號分隔）')
ap.add_argument('--preview', action='store_true', help='每序列只算關鍵時刻 full，檢查鏡頭')
a = ap.parse_args()
SPEC = json.load(open(a.spec))

from isaacsim import SimulationApp                               # noqa: E402
sim_app = SimulationApp({'headless': True, 'width': 1280, 'height': 720})
import numpy as np                                               # noqa: E402
from isaacsim.core.api import World                              # noqa: E402
from isaacsim.core.api.objects import FixedCuboid, GroundPlane, VisualCylinder   # noqa: E402
from isaacsim.core.prims import SingleArticulation               # noqa: E402
from isaacsim.sensors.camera import Camera                       # noqa: E402
from pxr import Gf, UsdGeom, UsdLux                              # noqa: E402

import door_asset_v3 as DA3                                      # noqa: E402
import wrist_v0_capture as W0                                    # noqa: E402
from isaac_common import import_urdf, physics_parts             # noqa: E402

ROBOT, AP = '/World/omni_bot', 0.020


def look_R(eye, tgt):
    z = (np.asarray(tgt, float) - np.asarray(eye, float))
    z /= np.linalg.norm(z)
    x = np.cross(z, np.array([0, 0, 1.0]))
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def main():
    from PIL import Image
    reg = json.load(open(os.path.join(EV, 'experiments', SPEC['reg'])))
    RD = os.path.join(EV, 'runs', SPEC['run'])
    Dz = np.load(os.path.join(RD, 'log.npz')); Dc = [str(x) for x in Dz['cols']]; DL = Dz['L']
    g = lambda n: DL[:, Dc.index(n)]                                  # noqa: E731
    R = np.c_[g('t'), g('bound'), g('q0'), g('q1'), g('q2'), *[g(f'q{k}') for k in range(3, 9)], g('finger1'), g('finger2'), g('door_deg')]
    os.makedirs(a.out, exist_ok=True)
    world = World(stage_units_in_meters=1.0, physics_dt=0.01, rendering_dt=0.01)
    stage = world.stage
    GroundPlane(prim_path='/World/ground', name='ground', z_position=0.0)
    for o in reg['walls'] + reg['furniture']:
        FixedCuboid(prim_path=f"/World/{o['name']}", name=o['name'], position=np.array(o['c']), scale=np.array(o['s']), color=np.array(o['rgb']))
    dauth = DA3.build_usd(stage, DA3.load(os.path.join(WS, reg['door']['asset'])), root='/World/door')
    ob = json.load(open(os.path.join(WS, reg['obstacles']['path'])))
    for o in ob['static_unknown']:
        y2 = math.radians(o['yaw_deg']) / 2
        FixedCuboid(prim_path=f"/World/unknown/{o['name']}", name=o['name'], position=np.array([o['x'], o['y'], o['size'][2] / 2]), scale=np.array(o['size']),
                    orientation=np.array([math.cos(y2), 0.0, 0.0, math.sin(y2)]), color=np.array([0.72, 0.52, 0.28]))
    import_urdf(os.path.join(EV, 'models/omni_bot_manip.urdf'), ROBOT, fix_base=False)
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(ROBOT))
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(float(R[0, 2]), float(R[0, 3]), 0.0))
    xf.AddRotateZOp().Set(float(math.degrees(R[0, 4])))
    k_ = UsdLux.DistantLight.Define(stage, '/World/key')
    k_.CreateIntensityAttr(1300.0)
    UsdGeom.Xformable(k_).AddRotateXYZOp().Set(Gf.Vec3f(-25.0, 20.0, 0.0))
    UsdLux.DomeLight.Define(stage, '/World/dome').CreateIntensityAttr(450.0)
    bodies, arts = physics_parts(stage, ROBOT)
    seqs = [s for s in SPEC['seqs'] if not a.only or s['name'] in a.only.split(',')]
    cams = {}
    for s in seqs:
        c = Camera(prim_path=f"/World/cams/{s['name']}", resolution=tuple(SPEC.get('res', [1920, 1080])), frequency=30)
        c.initialize()
        c.set_horizontal_aperture(AP)
        c.set_focal_length(AP / (2.0 * math.tan(math.radians(s['hfov_deg']) / 2.0)))
        c.set_clipping_range(0.05, 60.0)
        c.set_world_pose(position=np.array(s['eye'], float), orientation=W0.R_to_wxyz(look_R(s['eye'], s['tgt'])), camera_axes='ros')
        cams[s['name']] = c
    world.reset()
    from isaacsim.core.prims import RigidPrim
    leaf = RigidPrim(prim_paths_expr=dauth['leaf_prim'], name='leaf_replay'); leaf.initialize()
    res_all = json.load(open(os.path.join(RD, 'result.json')))
    dyn_paths = [ROBOT, dauth['leaf_prim']]
    CYL = None
    res_c = res_all.get('cyl')
    if res_c and res_c.get('log'):
        CYL = np.array(res_c['log'], float)
        cyl_v = VisualCylinder(prim_path='/World/cyl_replay', name='cyl_replay', position=CYL[0, 1:4], radius=float(res_c.get('radius', 0.015)), height=float(res_c.get('height', 0.20)), color=np.array([0.2, 0.6, 0.9]))
        dyn_paths.append('/World/cyl_replay')
    DRL, MKL = None, None
    dr_cubes = []
    if res_all.get('drawer') and res_all['drawer'].get('log'):
        import drawer_scene as DRS_
        dp = res_all['drawer']['pose_true']
        DRS_.set_pose(float(dp[0]), float(dp[1]), math.radians(float(dp[2])))
        from isaacsim.core.api.objects import VisualCuboid as _VC
        DRL = np.array(res_all['drawer']['log'], float)
        for j_, (nm_, c_, R_, h_) in enumerate(DRS_.shapes(0.0)):
            yq = math.atan2(R_[1, 0], R_[0, 0]) / 2
            col = np.array([0.80, 0.66, 0.45]) if nm_.startswith('drawer_cab') else np.array([0.70, 0.50, 0.30])
            dr_cubes.append((nm_, _VC(prim_path=f'/World/drawer_vis/c{j_}', name=f'dv{j_}', position=c_, scale=2 * h_, orientation=np.array([math.cos(yq), 0, 0, math.sin(yq)]), color=col)))
            if not nm_.startswith('drawer_cab'):
                dyn_paths.append(f'/World/drawer_vis/c{j_}')
        hb = DRS_.SPEC['drawer']['handle']['bar']
        hc = DRS_.to_world(hb['center'], 0.0, True)
        dr_cubes.append(('drawer_bar', VisualCylinder(prim_path='/World/drawer_vis/bar', name='dvbar', position=hc, radius=float(hb['radius']), height=float(hb['length']),
                                                      orientation=np.array([math.cos(math.pi / 4), math.sin(math.pi / 4), 0, 0]), color=np.array([0.6, 0.6, 0.65]))))
        dyn_paths.append('/World/drawer_vis/bar')
    mk_v = None
    if res_all.get('marker') and res_all['marker'].get('log'):
        MKL = np.array(res_all['marker']['log'], float)
        from isaacsim.core.api.objects import VisualCuboid
        y2 = math.radians(float(reg['marker']['axis_yaw_deg'])) / 2
        mk_v = VisualCuboid(prim_path='/World/marker_replay', name='marker_replay', position=MKL[0, 1:4], scale=np.array([0.14, 0.03, 0.026]),
                            orientation=np.array([math.cos(y2), 0.0, 0.0, math.sin(y2)]), color=np.array([0.85, 0.15, 0.15]))
        dyn_paths.append('/World/marker_replay')
    BNL, bin_v, obj_v = None, [], []
    if res_all.get('bin') and res_all['bin'].get('log'):
        from isaacsim.core.api.objects import VisualCuboid as _VC2
        BNL = np.array(res_all['bin']['log'], float)
        for nm_, pr_ in res_all['bin']['parts'].items():
            c_fp = np.array(pr_['c_base_link'], float) + np.array([0.0, 0.0, 0.05])
            bin_v.append((c_fp, _VC2(prim_path=f'/World/bin_replay/{nm_}', name=f'bin_{nm_}', position=c_fp, scale=2 * np.array(pr_['half'], float), color=np.array([0.85, 0.55, 0.2]))))
        dyn_paths.append('/World/bin_replay')
        for j_, o_ in enumerate(res_all['bin']['objs']):
            if o_.endswith('cyl'):
                v_ = cyl_v if CYL is not None else VisualCylinder(prim_path='/World/cyl_replay', name='cyl_replay', position=BNL[0, 4 + 7 * j_:7 + 7 * j_], radius=0.015, height=0.20, color=np.array([0.2, 0.6, 0.9]))
            else:
                from isaacsim.core.api.objects import VisualCuboid as _VC3
                v_ = mk_v if mk_v is not None else _VC3(prim_path='/World/marker_replay', name='marker_replay', position=BNL[0, 4 + 7 * j_:7 + 7 * j_], scale=np.array([0.14, 0.03, 0.026]), color=np.array([0.85, 0.15, 0.15]))
            obj_v.append(v_)
        CYL, MKL = None, None
    lp0, lq0 = [np.asarray(x, float)[0] for x in leaf.get_world_poses()]
    robot = SingleArticulation(prim_path=arts[0], name='omni_bot')
    robot.initialize()
    names = list(robot.dof_names)
    idx = [names.index(f'joint{i}') for i in range(1, 7)]
    f1, f2 = names.index('finger_joint1'), names.index('finger_joint2')
    q_full = np.array(robot.get_joint_positions(), dtype=np.float32)

    OFF = [0.0]                                                        # 背景：動態物件整體移到 100 m 外（不切換顯示，避免本體位姿不更新）
    O3 = lambda: np.array([OFF[0], OFF[0], 0.0])                       # noqa: E731

    def pose(row):
        q = q_full.copy()
        for k, i in enumerate(idx):
            q[i] = row[5 + k]
        q[f1], q[f2] = float(row[11]), float(row[12])
        yw = float(row[4])
        robot.set_world_pose(np.array([row[2] + OFF[0], row[3] + OFF[0], 0.0], dtype=np.float32), np.array([math.cos(yw / 2), 0.0, 0.0, math.sin(yw / 2)], dtype=np.float32))
        robot.set_joint_positions(q)
        robot.set_joint_velocities(np.zeros_like(q))
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        ph = -math.radians(float(row[13]))
        c_, s_ = math.cos(ph), math.sin(ph)
        pp = np.array([c_ * lp0[0] - s_ * lp0[1], s_ * lp0[0] + c_ * lp0[1], lp0[2]])
        w0_, x0_, y0_, z0_ = lq0; cw, sw = math.cos(ph / 2), math.sin(ph / 2)
        qq = np.array([cw * w0_ - sw * z0_, cw * x0_ - sw * y0_, cw * y0_ + sw * x0_, cw * z0_ + sw * w0_])
        pp = pp + O3()
        leaf.set_world_poses(positions=pp[None, :].astype(np.float32), orientations=qq[None, :].astype(np.float32))
        leaf.set_velocities(np.zeros((1, 6), dtype=np.float32))
        if CYL is not None:
            cyl_v.set_world_pose(position=np.array([np.interp(row[0], CYL[:, 0], CYL[:, k]) for k in (1, 2, 3)]) + O3())
        if DRL is not None:
            op_ = float(np.interp(row[0], DRL[:, 0], DRL[:, 1]))
            sh_ = {n_: c_ for n_, c_, _, _ in DRS_.shapes(op_)}
            for nm_, v_ in dr_cubes:
                if nm_ == 'drawer_bar':
                    v_.set_world_pose(position=DRS_.to_world(hb['center'], op_, True) + O3())
                elif not nm_.startswith('drawer_cab'):
                    v_.set_world_pose(position=sh_[nm_] + O3())
        if MKL is not None:
            mk_v.set_world_pose(position=np.array([np.interp(row[0], MKL[:, 0], MKL[:, k]) for k in (1, 2, 3)]) + O3())
        if BNL is not None:
            i_ = int(np.clip(np.searchsorted(BNL[:, 0], row[0]), 0, len(BNL) - 1))
            for j_, v_ in enumerate(obj_v):
                pq_ = BNL[i_, 4 + 7 * j_:11 + 7 * j_]
                v_.set_world_pose(position=np.array([np.interp(row[0], BNL[:, 0], BNL[:, 4 + 7 * j_ + k_]) for k_ in range(3)]) + O3(), orientation=pq_[3:7])
            yb = float(row[4]); cb, sb = math.cos(yb), math.sin(yb)
            for c_fp, v_ in bin_v:
                v_.set_world_pose(position=np.array([row[2] + cb * c_fp[0] - sb * c_fp[1], row[3] + sb * c_fp[0] + cb * c_fp[1], c_fp[2]]) + O3(), orientation=np.array([math.cos(yb / 2), 0.0, 0.0, math.sin(yb / 2)]))

    VIS = []
    for p_ in dyn_paths:
        pr_ = stage.GetPrimAtPath(p_)
        if not pr_.IsValid():
            continue
        if p_ == '/World/bin_replay':                                  # 收納盒上層非幾何節點：逐一隱藏盒片
            VIS += [c_ for c_ in pr_.GetChildren() if c_.IsA(UsdGeom.Imageable)]
        elif pr_.IsA(UsdGeom.Imageable):
            VIS.append(pr_)
    print(f'[ghost] 切換顯示 prim {len(VIS)}', flush=True)
    key_l = stage.GetPrimAtPath('/World/key').GetAttribute('inputs:intensity')
    dome_l = stage.GetPrimAtPath('/World/dome').GetAttribute('inputs:intensity')
    print('[ghost] 光源屬性', key_l.IsValid(), dome_l.IsValid(), flush=True)
    if not key_l.IsValid():
        key_l = stage.GetPrimAtPath('/World/key').GetAttribute('intensity')
        dome_l = stage.GetPrimAtPath('/World/dome').GetAttribute('intensity')
    k0, d0 = float(key_l.Get()), float(dome_l.Get())

    def vis(show):
        OFF[0] = 0.0 if show else 100.0

    def light(mode):                                                   # normal：原光源；dome：只留環境光（無硬陰影，取輪廓用）
        key_l.Set(k0 if mode == 'normal' else 0.0)
        dome_l.Set(d0 if mode == 'normal' else 1400.0)

    def grab(cam, path, row, n_min=10, n_max=60):
        prev = None
        for k_ in range(n_max):
            pose(row)
            world.step(render=True)
            im = np.asarray(cam.get_rgba())
            if not (im.ndim == 3 and im.shape[0] > 0 and float(im[:, :, :3].max()) > 0):
                continue
            im = im[:, :, :3].astype(np.uint8)
            if k_ >= n_min and prev is not None and float(np.abs(im.astype(float) - prev).mean()) < 0.05:
                break
            prev = im.astype(float)
        Image.fromarray(im).save(path)
        return k_

    for _ in range(40):
        pose(R[0])
        world.step(render=True)
    meta = dict(run=SPEC['run'], reg=SPEC['reg'], note='依實錄擺位＋算圖（非物理重跑）；行人隱藏', seqs={})
    for s in seqs:
        cam = cams[s['name']]
        times = [s['key']] if a.preview else s['times']
        kk = int(np.clip(np.searchsorted(R[:, 0], s['key']), 0, len(R) - 1))
        rec = []
        if not a.preview:
            vis(False)
            for mode in ('normal', 'dome'):
                light(mode)
                n_ = grab(cam, os.path.join(a.out, f"{s['name']}_bg_{mode}.png"), R[kk])
                print(f"[ghost] {s['name']} bg {mode} 穩定於 {n_} 步", flush=True)
            vis(True)
        for j, tt in enumerate(times):
            k = int(np.clip(np.searchsorted(R[:, 0], tt), 0, len(R) - 1))
            row = R[k]
            if j == 0:                                                 # 剛恢復顯示：先空拍兩次，避免本體停在隱藏前位姿
                light('normal')
                for _ in range(2):
                    grab(cam, os.path.join(a.out, '_discard.png'), row, n_min=20)
            ns = []
            for mode in (('normal',) if a.preview else ('normal', 'dome')):
                light(mode)
                ns.append(grab(cam, os.path.join(a.out, f"{s['name']}_{j:02d}_{mode}.png"), row))
            light('normal')
            rec.append(dict(j=j, t_req=float(tt), t=float(row[0]), base=[float(row[2]), float(row[3]), float(row[4])], door_deg=float(row[13]),
                            key=bool(abs(tt - s['key']) < 1e-6)))
            print(f"[ghost] {s['name']} {j} t={row[0]:.2f} 穩定 {ns} 步", flush=True)
        meta['seqs'][s['name']] = dict(spec=s, frames=rec)
    json.dump(meta, open(os.path.join(a.out, 'ghost_meta.json'), 'w'), ensure_ascii=False, indent=1)
    print('[ghost] 完成', flush=True)
    return 0


if __name__ == '__main__':
    rc = 99
    try:
        rc = main()
    except Exception:
        import traceback
        print('[ghost] 例外', traceback.format_exc(), flush=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)
