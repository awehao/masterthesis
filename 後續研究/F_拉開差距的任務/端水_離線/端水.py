#!/usr/bin/env python3
"""「手上夾的如果是一杯水，會不會灑」——用已經跑完的 Isaac 紀錄（100 Hz 實際關節與底盤位置）算，不是重跑。
12/30 02 點多先寫好的規則（看結果之前定的）：
 - 杯子：內半徑 35 mm、水深 80 mm；水面離杯口 10 mm（主要數字），另列「要留多少才不灑」。阻尼比 1 %。
 - 時間：從圓柱夾住（固定）到要放進盒子（放開）。
 - 水面：圓柱容器第一晃動模態 ω² = 1.841 (g/R) tanh(1.841 h/R)，其餘模態當作跟著慢慢變；杯子歪掉跟杯子加速一起算（杯子座標裡的側向比力）。
 - 最高水面 > 留的高度 ⇒ 灑。
用法：端水.py <輸出.json> <isaac.jsonl> …"""
import json, math, os, re, sys, time
import numpy as np
M = '/home/howardchen/masterthesis'
sys.path[:0] = [M + '/src/ammr_wholebody_mpc', M + '/evaluation']
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics
G, XI = 9.81, 1.8412
R, H, ZETA, DT = 0.035, 0.080, 0.01, 0.01


def slosh(ax, R=R, H=H, z=ZETA):
    """ax：(n,2) 杯子座標的側向比力（m/s²）。回傳每個時刻杯壁最高水面（m）。"""
    w2 = XI * G / R * math.tanh(XI * H / R); w = math.sqrt(w2)
    k1 = 2.0 / (XI ** 2 - 1.0)                              # 第一模態占靜態傾斜的比例 0.837
    sub = 10; dt = DT / sub
    p, v = ax[0] / G, np.zeros(2)                           # 從當下的靜態水面開始
    out = np.empty(len(ax))
    for i in range(len(ax)):
        a0 = ax[i - 1] if i else ax[0]
        for j in range(sub):
            a = a0 + (ax[i] - a0) * (j + 1) / sub
            v = v + dt * (w2 * (a / G - p) - 2 * z * w * v); p = p + dt * v
        out[i] = R * np.linalg.norm(k1 * p + (1 - k1) * ax[i] / G)
    return out


def main():
    K = WholeBodyKinematics.from_urdf_file(sys.argv[1]) if sys.argv[1].endswith('.urdf') else None
    out, fs = sys.argv[2], sys.argv[3:]
    res = []
    for f in fs:
        for line in open(f):
            r = json.loads(line)
            d = '%s/evaluation/runs/m8house_d2_unified_%d/' % (M, r['run'])
            o = dict(g=r['group'], s='%s%s' % (r.get('lay') or 'A', r['seed']), run=r['run'], ok=str(r.get('verdict', '')).startswith('OK'))
            res.append(o)
            try:
                t = re.findall(r't=([\d.]+) (cyl_attach_fixed_joint|obj_detach_fixed_joint) \{\'obj\': \'/World/cyl\'', open(d + 'sim.log').read())
                ta = [float(a) for a, w in t if w.startswith('cyl')][0]; tb = [float(a) for a, w in t if w.startswith('obj')][0]
                L = np.load(d + 'log.npz')['L']
                L = L[(L[:, 0] >= ta) & (L[:, 0] <= tb + 1e-6)][:, :10]
                T = np.array([K.fk(q, 'link_tcp') for q in L[:, 1:10]])
                P = T[:, :3, 3]; up = T[:, :3, :3] @ T[0, :3, :3].T            # 夾住當下圓柱是直的
                A = np.zeros_like(P); A[1:-1] = (P[2:] - 2 * P[1:-1] + P[:-2]) / DT ** 2
                f_ = A + np.array([0, 0, G])
                lat = np.einsum('nji,nj->ni', up, f_)[:, :2]                   # 比力轉到杯子座標，取側向
                h = slosh(lat)
                o.update(T=tb - ta, h_mm=float(h.max() * 1e3), tilt_deg=float(np.degrees(np.arccos(np.clip(up[:, 2, 2], -1, 1))).max()),
                         a_max=float(np.linalg.norm(A[:, :2], axis=1).max()), a_rms=float(np.sqrt((A[:, :2] ** 2).sum(1).mean())),
                         base_v=float(np.hypot(np.diff(L[:, 1]), np.diff(L[:, 2])).mean() / DT))
            except Exception as e:                                             # noqa: BLE001
                o['err'] = repr(e)[:120]
            time.sleep(0.3)
    json.dump(res, open(out, 'w'), ensure_ascii=False, indent=0)


if __name__ == '__main__':
    main()
