#!/usr/bin/env python3
"""給全域路徑規劃看的掃描（12/25；預設不用）：走動中的人，移到「車子走到那裡時他會在的位置」。
原因：Nav2 的代價圖把當下看到的人當成靜止障礙，每秒重畫一次路。人慢慢橫越時，路一下畫在他前面、一下畫在他後面；
畫在前面時車子要跟著他同方向並排走才繞得過去（完整任務種子 3：並排 12 s 才改從後面過）。
做法：
  1. 會車層認得、正在走的人（scan_peds 的 G）：打到他的光束改成兩旁背景的距離 ⇒ 他現在的位置會被清掉，不留殘影
     （直接當無回波不行：Nav2 對無回波的光束不清地圖，剛才標的位置會一直留著）。
  2. 算出車子以名目速度走直線最早碰得到他的時間 τ（上限 T_MAX），在他 τ 秒後的位置放一個同半徑的圓，用圓面距離取代光束。
  3. PLAN_PEDS_FRONT＝秒數（預設 0＝不加）：他前方再多擋這幾秒會走到的地方。車要好幾秒才穿得過他的走道，這段時間他還在往前走；
     只放一個圓，規劃器會以為從前面繞得過去，結果車一直跟他同方向賽跑（Isaac 第 551 趟：並排 10 s、多走 2.2 m）。
靜物、不確定在不在走的東西完全照原樣。近距避讓仍由會車層與 CBF 用當下的位置處理。"""
import math
import os

import numpy as np

_f = lambda k, d: float(os.environ.get(k, d))                         # noqa: E731
V_R, T_MAX = _f('PS_V', '0.24'), _f('PS_TMAX', '5.0')                 # 車的名目速度（m/s）、最多往前推幾秒
FRONT = _f('PLAN_PEDS_FRONT', '0')                                    # 他前方多擋幾秒的路（0＝不加，原行為）
T_PLAN = _f('PLAN_PEDS_TMAX', str(T_MAX))                             # 給規劃器的位置最多往前推幾秒（不設＝T_MAX；磨平仍用 T_MAX）
V_MIN, PAD_A, PAD_R = _f('PS_VMIN', '0.08'), 0.12, 0.25               # 多快才算在走、遮掉的角度與距離多留多少（m）
FAR = 3.2                                                             # 兩旁都沒回波時補的距離（m）：大於標記上限 2.5、夠把射線清到 3.0


def t_meet(d, v, vr=V_R, tmax=T_MAX):
    """車在原點以 vr 直走，最早多久碰得到位在 d、速度 v 的人；追不上 ⇒ tmax。"""
    a, b, c = float(v @ v) - vr * vr, 2.0 * float(d @ v), float(d @ d)
    if abs(a) < 1e-9:
        return min(max(-c / b, 0.0), tmax) if b < 0 else tmax
    q = b * b - 4.0 * a * c
    if q < 0:
        return tmax
    r = [x for x in ((-b - math.sqrt(q)) / (2 * a), (-b + math.sqrt(q)) / (2 * a)) if x > 0]
    return min(min(r), tmax) if r else tmax


def plan_scan(q, rg, amin, ainc, G, predict=True, tmax=None, vhi=9.0, cap=False, blind=None, front=None):
    """q：車的位姿（地圖座標）；rg：掃描距離；G：在走的人（x＝[px,py,vx,vy]、r）。回新的掃描（同長度）。
    blind：立柱盲區（這些光束維持原樣：畫了也沒有光束能把它清掉）。predict=False 只把人清掉；tmax／vhi／cap 是比較用的變化，都沒有比預設好。"""
    tmax = T_PLAN if tmax is None else tmax
    rg = np.asarray(rg, float)
    out, n = rg.copy(), len(rg)
    if not len(G):
        return out
    b = q[2] + amin + ainc * np.arange(n)
    wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi          # noqa: E731
    disc = []
    for k in G:
        v = np.asarray(k.x[2:4], float)
        d = np.asarray(k.x[:2], float) - np.asarray(q[:2], float)
        D, r = float(np.hypot(*d)), max(float(k.r), 0.25)
        if not V_MIN <= float(np.hypot(*v)) <= vhi or D < r + 0.05:
            continue
        a = math.atan2(d[1], d[0])
        w = math.asin(min(1.0, (r + PAD_A) / D))
        s = np.nonzero((np.abs(wrap(b - a)) <= w) & np.isfinite(rg) & (np.abs(rg - D) <= r + PAD_R))[0]
        if len(s):
            i = s[np.argsort(wrap(b[s] - a))]                         # 由右到左；兩旁各往外找 3 條光束的背景
            side = [rg[(i[0] - j) % n] for j in (1, 2, 3)] + [rg[(i[-1] + j) % n] for j in (1, 2, 3)]
            side = [x for x in side if np.isfinite(x) and x > D + 0.1]
            out[s] = min(side) if side else FAR
        if predict:
            T = t_meet(d, v, tmax=tmax)
            disc += [(d + v * T * f, r) for f in ((0.0, 0.5, 1.0) if cap else (1.0,))]
            fr = FRONT if front is None else front
            if fr > 0:
                m = max(1, int(math.ceil(float(np.hypot(*v)) * fr / (0.8 * r))))   # 圓與圓的間隔 ≤0.8 半徑，中間不留縫
                disc += [(d + v * (T + fr * (j + 1) / m), r) for j in range(m)]
    for c, r in disc:
        D = float(np.hypot(*c))
        if D < r + 0.35:                                              # 預測位置已在車邊：交給會車層與 CBF，不在自己腳下放障礙
            continue
        e = wrap(b - math.atan2(c[1], c[0]))
        p = D * np.sin(e)
        h = (np.abs(e) < math.pi / 2) & (np.abs(p) < r)
        hit = D * np.cos(e[h]) - np.sqrt(r * r - p[h] ** 2)
        x = out[h]
        out[h] = np.where(np.isfinite(x), np.minimum(x, hit), hit)
    if blind is not None:
        out[blind] = rg[blind]
    return out
