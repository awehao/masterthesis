#!/usr/bin/env python3
"""E0 第二住宅布局（格局 B，保留格局；11/27 規劃「第二布局不參與調參」）。2026-11-29 建立。
與格局 A（m8_house_r2w3，20261121_m8_house_r2w3_scene.json）同外殼尺寸與同一門資產（門局部座標 door_local_v3 不動、門向臥室開），其餘全部重排：
  - 起點：臥室東側（門鎖側）(2.9, −4.1)，A 為 (1.5, −4.5)；
  - 臥室家具：床移到東南角、書桌與矮櫃在西牆、小桌靠南牆；
  - 客廳：茶几移到西半部 (−1.9, 4.4)，從東側接近（A 茶几在東半部、從西側接近）；電視櫃移到東牆、沙發在西牆；
  - 客廳↔取物區開口：x∈[−2.0, 0.0]（A：x∈[−1.0, 1.0]；v1 曾為 [1,3]，見 OPEN2 註解）；
  - 抽屜櫃：取物區東牆、櫃面朝 −x（偏航 −90°），A 在西牆、櫃面朝 +x（偏航 90°）；
  - 未知靜物 5 個、行人 4 位：重新放置，沿用 A 的規則（行人橫越機器人路線、端點離預期路線 ≥1.2 m、離家具 ≥0.40 m、不進靜態地圖）。
本檔不依任何實跑結果調整；建好後只做幾何可行性核對（地圖淨空、端點距離），不跑任務調參。
    python3 evaluation/m8_house_scene_build_e0b.py"""
import json
import math
import os

import numpy as np
import yaml

import m8_house_scene_build_r2 as R

WS = R.WS
WORLD = 'src/ammr_bringup/worlds/mission_house_e0b.sdf'
MAP = 'src/ammr_bringup/maps/mission_house_e0b'
OBS = 'evaluation/results/mission/mission_obstacles_m8_house_e0b.json'
REG = 'evaluation/experiments/20261129_m8_house_e0b_scene.json'   # v2 覆寫同檔（v1 雜湊見決策紀錄）
XI, Y_BED, Y_LIV, Y_RIGHT, WT, WH, IT = R.XI, R.Y_BED, R.Y_LIV, R.Y_RIGHT, R.WT, R.WH, R.IT
OPEN2 = (-2.0, 0.0)                      # 客廳↔取物區開口（淨寬 2.0 m，同 A；位置西移 1 m）。v2（11/29）：v1 為 x∈[1,3]，到抽屜櫃的末段沿 +y 側向接近 ⇒ 線上選位偏到最側、手臂離拉開的抽屜面板 ≤5 mm（替身 e0bM1、Isaac 348／350 皆在抽屜取筆段被淨空核對擋下）；Howard 選「調整 B」⇒ 開口改到抽屜櫃的西南方，末段正面接近（同 A 的幾何關係）
DRAWER_POSE = (4.83, 10.6, -90.0)       # 櫃背離東牆（x＝5）20 mm，櫃面朝 −x，抽屜沿 −x 拉出
START = dict(x=2.9, y=-4.1, yaw_deg=90.0, note='格局 B 臥室起點／終點（門鎖側，面向門牆 +y）')
PRIORS = dict(B_PICK_PRIOR='-1.0,4.4,3.1416', B_DR_PRIOR='3.5,10.6,0.0', CYL_SIDE='east', PICK_RET_Y_MAX='-3.6',
              note='粗先驗與 A 同樣由地圖家具位置換算（茶几側緣外 0.6 m 面向桌、抽屜櫃面前 1.33 m 面向櫃）；回程完成線＝起點 y＋0.5')


def scene():
    w, f = R.wall, R.furn
    xo0, xo1, yo0, yo1 = XI[0] - WT, XI[1] + WT, Y_BED[0] - WT, Y_RIGHT[1] + WT
    W = [w('wall_top', xo0, XI[0], yo0, yo1), w('wall_bottom', XI[1], xo1, yo0, yo1), w('wall_left', XI[0], XI[1], yo0, Y_BED[0]), w('wall_right', XI[0], XI[1], Y_RIGHT[1], yo1),
         w('partition_door_a', XI[0], -1.5, 0.0, IT), w('partition_door_b', 2.5, XI[1], 0.0, IT),
         w('partition_right_a', XI[0], OPEN2[0], Y_LIV[1], Y_RIGHT[0]), w('partition_right_b', OPEN2[1], XI[1], Y_LIV[1], Y_RIGHT[0])]
    wood, dark, blue, pale = (0.80, 0.66, 0.45), (0.22, 0.22, 0.26), (0.30, 0.45, 0.70), (0.86, 0.80, 0.68)
    F = [f('bed', '床', 3.4, -5.9, 1.5, 2.0, 0.5, blue, 'bedroom'), f('desk', '書桌', -4.65, -5.4, 0.6, 1.4, 0.75, wood, 'bedroom'),
         f('dresser', '矮櫃', -4.72, -2.6, 0.5, 0.9, 0.9, wood, 'bedroom'), f('nightstand', '床頭櫃', 4.6, -4.5, 0.45, 0.45, 0.5, wood, 'bedroom'),
         f('side_table_bed', '小桌', 0.2, -6.6, 1.0, 0.6, 0.6, pale, 'bedroom'),
         f('tv_stand', '電視櫃', 4.72, 4.4, 0.5, 1.8, 0.5, wood, 'living'), f('tv', '電視', 4.85, 4.4, 0.08, 1.1, 1.15, dark, 'living'), f('media_cabinet', '邊櫃', 4.72, 1.6, 0.5, 0.6, 0.6, wood, 'living'),
         f('loveseat', '雙人沙發', -3.0, 7.3, 1.5, 0.9, 0.8, dark, 'living'), f('coffee_table', '茶几', -1.9, 4.4, 0.6, 1.1, 0.45, pale, 'living'),
         f('sofa', '沙發', -4.3, 4.4, 0.9, 2.0, 0.8, dark, 'living'), f('end_table_a', '邊桌', -4.6, 1.2, 0.5, 0.5, 0.5, wood, 'living'), f('end_table_b', '邊桌', 4.6, 7.4, 0.5, 0.5, 0.5, wood, 'living'),
         f('cabinet_a', '收納櫃', 4.72, 8.95, 0.55, 1.1, 1.0, wood, 'right'), f('cabinet_b', '收納櫃', -4.72, 10.4, 0.55, 1.1, 1.0, wood, 'right'),
         f('shelf', '層架', -2.0, 12.27, 2.2, 0.45, 1.2, wood, 'right')]
    return W, F


def unknowns():
    """未知物與行人（事前明示設計值；規則同 A：不抽樣、不依機器人結果調整、不進靜態地圖、真值不進感知或在線控制）。"""
    st = [dict(name='unknown_l1', kind='box', x=1.8, y=5.4, size=[0.40, 0.30, 0.40], yaw_deg=-25.0),
          dict(name='unknown_l2', kind='box', x=-3.3, y=2.4, size=[0.35, 0.35, 0.30], yaw_deg=20.0),
          dict(name='unknown_l3', kind='box', x=3.6, y=2.9, size=[0.30, 0.40, 0.30], yaw_deg=-10.0),
          dict(name='unknown_l4', kind='chair', x=0.2, y=7.0, size=[0.45, 0.45, 0.90], yaw_deg=30.0),        # v2：隨開口移到開口東緣外（A 的椅子在 A 開口西緣外）
          dict(name='unknown_r1', kind='box', x=-0.4, y=10.2, size=[0.35, 0.35, 0.30], yaw_deg=-15.0)]
    wk = [dict(name='walker_b1', p0=[-2.6, -2.9], p1=[4.25, -2.9], speed_mps=0.25, dwell_s=1.0, phase_s=0.0, radius=0.25, height=1.7),     # 臥室：橫切起點→門
          dict(name='walker_l1', p0=[-3.4, 2.0], p1=[3.7, 2.0], speed_mps=0.25, dwell_s=1.0, phase_s=9.0, radius=0.25, height=1.7),      # 客廳：橫切門→茶几
          dict(name='walker_l2', p0=[-2.6, 6.0], p1=[4.0, 6.0], speed_mps=0.20, dwell_s=1.5, phase_s=20.0, radius=0.25, height=1.7),     # 客廳：橫切茶几→開口
          dict(name='walker_r1', p0=[2.6, 11.7], p1=[-0.3, 11.7], speed_mps=0.25, dwell_s=1.2, phase_s=5.0, radius=0.25, height=1.7)]     # 取物區：北側經過、不橫越（同 A r2w2）
    return st, wk


def route():
    """預期路線（核對用折線，map）：起點→門前→穿門→茶几東側→開口→抽屜櫃前→開口→門→起點。"""
    pk = [float(v) for v in PRIORS['B_PICK_PRIOR'].split(',')]
    dr = [float(v) for v in PRIORS['B_DR_PRIOR'].split(',')]
    oc = ((OPEN2[0] + OPEN2[1]) / 2, Y_LIV[1] + 0.06)
    return np.array([[START['x'], START['y']], [1.2, -1.6], [0.5, 0.0], [0.5, 0.8], pk[:2], oc, dr[:2]])


def seg_dist(p, a, b):
    p, a, b = map(np.asarray, (p, a, b))
    t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-9), 0, 1)
    return float(np.linalg.norm(p - (a + t * (b - a))))


def seg_cross(a, b, c, d):
    def o(p, q, r):
        return np.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
    return o(a, b, c) != o(a, b, d) and o(c, d, a) != o(c, d, b)


def write_sdf(W, F):
    L = ['<?xml version="1.0"?>', '<!-- E0 第二住宅布局（格局 B）：由 evaluation/m8_house_scene_build_e0b.py 產生，勿手改。門與門資產牆由 door_asset_v3 建；抽屜櫃與代理物由各自資產建；未知物與行人不在本檔。 -->',
         '<sdf version="1.9">', '  <world name="mission_house_e0b">',
         '    <model name="ground_plane"><static>true</static><link name="link"><collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision></link></model>']
    for o in W + F:
        c, s, rgb = o['c'], o['s'], o['rgb']
        col = f"{rgb[0]} {rgb[1]} {rgb[2]} 1"
        L += [f'    <model name="{o["name"]}">', '      <static>true</static>', f'      <pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 0 0</pose>', '      <link name="link">',
              f'        <collision name="c"><geometry><box><size>{s[0]:.4f} {s[1]:.4f} {s[2]:.4f}</size></box></geometry></collision>',
              f'        <visual name="v"><geometry><box><size>{s[0]:.4f} {s[1]:.4f} {s[2]:.4f}</size></box></geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>',
              '      </link>', '    </model>']
    L += ['  </world>', '</sdf>', '']
    open(os.path.join(WS, WORLD), 'w', encoding='utf-8').write('\n'.join(L))


NO_CROSS = {'walker_r1'}                # 取物區行人同 A：北側經過、不橫越


def checks(W, F, st, wk):
    """幾何核對：行人端點離預期路線 ≥1.2 m、離家具 ≥0.40 m、每位行人路段與路線相交；未知物不壓家具；起點與先驗位姿淨空 ≥0.45 m。"""
    rt = route()
    segs = list(zip(rt[:-1], rt[1:]))
    boxes = [(o['name'], o['c'][0] - o['s'][0] / 2, o['c'][0] + o['s'][0] / 2, o['c'][1] - o['s'][1] / 2, o['c'][1] + o['s'][1] / 2) for o in W + F]
    boxes += [('drawer_cabinet', *R.drawer_footprint())]

    def box_d(p):
        return min(math.hypot(max(b[1] - p[0], 0, p[0] - b[2]), max(b[3] - p[1], 0, p[1] - b[4])) for b in boxes)
    out = dict(walkers={}, unknown={}, poses={})
    for w_ in wk:
        dr = [min(seg_dist(p, a, b) for a, b in segs) for p in (w_['p0'], w_['p1'])]
        cr = any(seg_cross(w_['p0'], w_['p1'], a, b) for a, b in segs) or w_['name'] in NO_CROSS
        df = [box_d(p) - w_['radius'] for p in (w_['p0'], w_['p1'])]
        out['walkers'][w_['name']] = dict(end_route_m=[round(x, 2) for x in dr], crosses_route=bool(cr), end_furn_m=[round(x, 2) for x in df], ok=bool(min(dr) >= 1.2 and cr and min(df) >= 0.40))
    for s_ in st:
        out['unknown'][s_['name']] = dict(furn_m=round(box_d((s_['x'], s_['y'])) - max(s_['size'][:2]) / 2, 2), route_m=round(min(seg_dist((s_['x'], s_['y']), a, b) for a, b in segs), 2))
    for k, p in (('start', (START['x'], START['y'])), ('pick_prior', rt[4]), ('dr_prior', rt[6])):
        out['poses'][k] = dict(clear_m=round(box_d(p), 2), ok=bool(box_d(p) >= 0.45))
    out['all_ok'] = all(v['ok'] for v in out['walkers'].values()) and all(v['ok'] for v in out['poses'].values()) and all(v['furn_m'] > 0.05 for v in out['unknown'].values())
    return out


def main():
    R.DRAWER_POSE, R.MAP = DRAWER_POSE, MAP                    # R.write_map／drawer_footprint 讀模組常數
    W, F = scene()
    write_sdf(W, F)
    mp = R.write_map(W, F)
    st, wk = unknowns()
    ck = checks(W, F, st, wk)
    json.dump(dict(schema='mission_obstacles/1', map=WORLD, rule='事前明示設計值；不抽樣、不依機器人結果調整；不進靜態地圖；真值不進感知或在線控制；格局 B（E0 保留格局）沿用 A 的 r2w2 規則：行人橫越機器人預期路線、端點離路線 ≥1.2 m、離家具 ≥0.40 m',
                   static_unknown=st, walkers=wk, checks=ck), open(os.path.join(WS, OBS), 'w'), ensure_ascii=False, indent=1)
    mk = yaml.safe_load(open(os.path.join(WS, R.MARKER)))
    dspec = yaml.safe_load(open(os.path.join(WS, R.DRAWER)))
    cx, cy, yaw = DRAWER_POSE
    c_, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    m = dspec['marker_placement']['center']
    sha = R.sha
    reg = dict(name='m8_house_e0b', version='v2（開口移到 x∈[−2,0]、椅子隨開口移；v1 試跑抽屜段淨空不足）', created='2026-11-29（E0 第二住宅布局＝保留格局，不參與調參；同 A 外殼與門資產，家具、起點、開口、抽屜櫃牆面與朝向、茶几位置與接近側、未知物、行人全部重排）',
               reference='預口試論文/方法導向實驗與消融規劃_20261127.tex 第六節', layout_a='evaluation/experiments/20261121_m8_house_r2w3_scene.json',
               frame='門局部座標（door_local_v3）；同 A', dims=dict(interior_x=list(XI), bedroom_y=list(Y_BED), living_y=list(Y_LIV), right_y=list(Y_RIGHT), wall_t=WT, inner_t=IT, wall_h=WH, opening2_x=list(OPEN2)),
               rooms=dict(bedroom='起始房（y<0）：起點（門鎖側）、床（東南角）、書桌與矮櫃（西牆）、床頭櫃、小桌', living='客廳：茶几（西半部，東側接近）、沙發（西牆）、電視櫃（東牆）；行人與未知物', right='取物區：開口 x∈[−2,0]；抽屜櫃（東牆、櫃面朝 −x）＋代理物、收納櫃、層架'),
               world=dict(path=WORLD, sha256=sha(WORLD)), door=dict(asset=R.DOOR, sha256=sha(R.DOOR), builder='evaluation/door_asset_v3.py', opening_x=[0.0, 1.0], opens_toward='臥室（y<0）'),
               drawer=dict(asset=R.DRAWER, sha256=sha(R.DRAWER), pose=list(DRAWER_POSE), builder='evaluation/house_assets.py（drawer_asset.build_usd＋偏航）', footprint=R.drawer_footprint(), pull_dir=[round(s_, 6), round(-c_, 6)], travel=float(dspec['drawer']['joint']['upper']), target_open=float(dspec['target_open_m']),
                           note='淺版（櫃深 0.30）；偏航 −90°（A 為 90°）'),
               marker=dict(asset=R.MARKER, sha256=sha(R.MARKER), center_world=[round(cx + c_ * m[0] - s_ * m[1], 4), round(cy + s_ * m[0] + c_ * m[1], 4), m[2]], center_drawer=list(m), axis_yaw_deg=yaw + float(dspec['marker_placement']['yaw_deg']), placement_from=R.DRAWER, across_flats=mk['across_flats'], length=mk['length'], mass_kg=mk['mass_kg']),
               obstacles=dict(path=OBS, sha256=sha(OBS), n_static_unknown=len(st), n_walkers=len(wk), walker_speed_mps=0.20), start=dict(pose=START), priors=PRIORS,
               static_map=dict(yaml=MAP + '.yaml', yaml_sha256=sha(MAP + '.yaml'), pgm=MAP + '.pgm', pgm_sha256=sha(MAP + '.pgm'), **mp),
               walls=W, furniture=F, deviations=['同 A：門扇向臥室側開、尺寸為工程設計值、家具為方盒代理'],
               not_included='天花板；任何調參；任務實跑前只做幾何核對')
    json.dump(reg, open(os.path.join(WS, REG), 'w'), ensure_ascii=False, indent=1)
    print(json.dumps(dict(map=mp['shape'], drawer=reg['drawer']['footprint'], pull=reg['drawer']['pull_dir'], marker=reg['marker']['center_world'], checks=ck), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
