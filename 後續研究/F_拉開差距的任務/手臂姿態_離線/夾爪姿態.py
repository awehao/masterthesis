#!/usr/bin/env python3
"""夾爪姿態用 roll/pitch/yaw 三個角寫的時候，任務途中離奇異（pitch＝±90°）多近。用已跑完的新版整趟（100 Hz 紀錄，每 5 筆取 1）。
ZYX（最常用）的 RPY→角速度矩陣條件數 = (1+|sin p|)/|cos p| 的平方根。另外列 XYZ、ZYZ 兩種寫法，看有沒有哪一種整趟都避得開。"""
import sys, numpy as np
M='/home/howardchen/masterthesis'; sys.path[:0]=[M+'/src/ammr_wholebody_mpc']
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics as W
K=W.from_urdf_file(M+'/evaluation/models/omni_bot_wholebody_expanded.urdf')
for run in sys.argv[1:]:
    d='%s/evaluation/runs/m8house_d2_unified_%s/'%(M,run)
    L=np.load(d+'log.npz')['L'][::5]
    R=np.array([K.fk(q,'link_tcp')[:3,:3] for q in L[:,1:10]])
    dist={'ZYX':np.degrees(np.arccos(np.abs(np.clip(R[:,2,0],-1,1)))),          # sin p = -R20 ⇒ 離 90° 的角度
          'XYZ':np.degrees(np.arccos(np.abs(np.clip(R[:,0,2],-1,1)))),
          'ZYZ':np.degrees(np.arcsin(np.clip(np.hypot(R[:,0,2],R[:,1,2]),0,1)))}
    b=L[:,40]; f=L[:,41]
    print(run,'整趟 %d 筆'%len(L))
    for k,v in dist.items():
        i=int(v.argmin()); print('  %s 離奇異最近 %.2f°（t=%.1f）；<5° 的時間 %.1f s、<15° %.1f s'%(k,v[i],L[i,0],(v<5).sum()*.05,(v<15).sum()*.05))
    z=R[:,:,2]; print('  夾爪前方向（z 軸）離水平的角度：中位 %.0f°，範圍 %.0f–%.0f°；工具 x 軸離鉛直 最小 %.1f°'%(np.median(np.degrees(np.arcsin(z[:,2]))),np.degrees(np.arcsin(z[:,2].min())),np.degrees(np.arcsin(z[:,2].max())),dist['ZYX'].min()))
