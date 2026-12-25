#!/usr/bin/env python3
"""把時間也算進去的局部規劃（12/25 原型；Howard「有更好的嗎」）。狀態＝(時間, x, y)：在 12 s、±3.6 m 內找「先過、後過、還是等」哪個最省時間，之後接靜態地圖的最短路。
行人照等速往前推；6 s 以內離人不准小於 8 cm，再久的只加代價（越久越不準）。時空搜尋的概念：Kollmitz 等 ECMR 2015、SIPP（Phillips & Likhachev, ICRA 2011）；這裡是最簡單的固定時間格 A*。"""
import ctypes
import math
import os
import subprocess

import numpy as np

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'plan_time.c')
_SO = os.path.expanduser('~/.cache/avoid_bench/libplan_time_%d.so' % int(os.path.getmtime(_SRC)))
if not os.path.exists(_SO):                                           # 第一次用（或 .c 改過）才編譯
    os.makedirs(os.path.dirname(_SO), exist_ok=True)
    subprocess.run(['gcc', '-O3', '-march=native', '-shared', '-fPIC', '-o', _SO + '.%d' % os.getpid(), _SRC, '-lm'], check=True)
    os.replace(_SO + '.%d' % os.getpid(), _SO)
LIB = ctypes.CDLL(_SO)
_u = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte))       # noqa: E731
_f = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))       # noqa: E731
_d = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))      # noqa: E731
_i = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_int))         # noqa: E731
D = ctypes.c_double


def plan(cost, res, ox, oy, q, goal, peds, v=0.24, R=0.30, dh=0.08, ds=0.50, ws=2.0, th=6.0, ww=1.0, mult=2.0, T=12.0, half=3.6):
    """cost：代價圖（uint8，≥253＝不能走，已拿掉走動的人）；peds：[(x,y,vx,vy,r)]。回 (路徑 n×2, 局部段的時間, 有沒有等待) 或 None。"""
    H, W = cost.shape
    cell = lambda x, y: (int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res)))   # noqa: E731
    gr, gc = cell(*goal[:2])
    if not (0 <= gr < H and 0 <= gc < W):
        return None
    tg = np.empty((H, W), np.float32)
    if LIB.togo(_u(cost), H, W, gr, gc, D(mult), _f(tg)) < 0:
        return None
    P = np.ascontiguousarray(np.array(peds, float).reshape(-1, 5))
    par = np.array([v, R, dh, ds, ws, th, ww], float)
    out = np.empty((400, 3))
    n = LIB.plan_t(_u(cost), H, W, D(res), D(ox), D(oy), _f(tg), D(q[0]), D(q[1]), gr, gc, _d(P), len(P), _d(par), D(mult), int(half / (2 * res)), int(T / (res / v)), _d(out), 400)
    if n < 1:
        return None
    L = out[:n]
    r, c = cell(L[-1, 0], L[-1, 1])
    b = np.empty(6000, np.int32)
    m = LIB.descend(_f(tg), H, W, r, c, _i(b), 6000)
    tail = np.c_[ox + (b[1:m] % W + 0.5) * res, oy + (b[1:m] // W + 0.5) * res]
    mv = np.r_[True, np.hypot(*np.diff(L[:, :2], axis=0).T) > 1e-6] if n > 1 else np.array([True])
    X = np.vstack([L[mv, :2], tail]) if len(tail) else L[mv, :2].copy()
    return np.ascontiguousarray(X), L, int((~mv).sum())
