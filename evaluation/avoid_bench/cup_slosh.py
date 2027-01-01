"""-cup：假設杯子固定在車前 0.5 m（手臂不動）水晃多高（mm），和「手臂把車的動作磨平」時晃多高、手要動多遠。H＝lockstep 的 rows（t,x,y,θ,vx,vy,ω…，20 Hz）。
水面模型同 後續研究/F_拉開差距的任務/端水_離線/端水.py（內半徑 35 mm、水深 80 mm、第一晃動模態、阻尼 1%）。"""
import math
import numpy as np
G, XI, R, HW, Z, DT, X0 = 9.81, 1.8412, 0.035, 0.080, 0.01, 0.05, 0.50


def slosh(A):
    w2 = XI * G / R * math.tanh(XI * HW / R); w = math.sqrt(w2); k1 = 2.0 / (XI ** 2 - 1.0); n = 40; dt = DT / n; p, v, m = A[0] / G, np.zeros(2), 0.0
    for i in range(len(A)):
        a0 = A[i - 1] if i else A[0]
        for j in range(n):
            a = a0 + (A[i] - a0) * (j + 1) / n
            v = v + dt * (w2 * (a / G - p) - 2 * Z * w * v); p = p + dt * v
            if j % 10 == 9:
                m = max(m, R * math.hypot(*(k1 * p + (1 - k1) * a / G)))
    return m * 1e3


def cup(H):
    th = np.unwrap(H[:, 3]); P = np.c_[H[:, 1] + X0 * np.cos(th), H[:, 2] + X0 * np.sin(th)]; V = np.diff(P, axis=0) / DT; A = lambda V: np.diff(V, axis=0, prepend=V[:1]) / DT
    o = [round(slosh(A(V)), 1)]
    for n in (6, 10, 14):                                              # 手臂：杯子的速度＝車前那一點速度的 Hann 平均（只用過去），手相對車最多差多遠
        k = np.hanning(n + 2)[1:-1]; k /= k.sum(); F = np.stack([np.convolve(np.r_[np.zeros(n - 1), V[:, i]], k, 'valid') for i in range(2)], 1)
        o += [round(slosh(A(F)), 1), round(1e3 * float(np.hypot(*((np.cumsum(F - V, 0) * DT).T)).max()))]
    return o


def hard(H):
    """整段車速在 0.1 s 內變化超過 1、2、3 m/s² 各幾次（隔 0.5 s 以上算不同次）、最大多少。"""
    V = H[:, 4:6]; d = np.linalg.norm(V[2:] - V[:-2], axis=1) / (2 * DT); o = []
    for c in (1, 2, 3):
        j = np.where(d > c)[0]; o.append(int((np.diff(j, prepend=-999) > 10).sum()))
    return o + [round(float(d.max()), 2)]
