#!/usr/bin/env python3
"""強化學習對手的訓練環境（照 N²M² 的分工：學的部分決定底盤怎麼走，手臂用反解跟上夾爪要走的軌跡）。整批在 GPU 上跑。

題目：從 切軌跡.py 存的段落隨機抽一段，夾爪軌跡是給定的；起點隨機偏移，旁邊隨機放障礙（站著的、會動的）。
每拍 0.05 s：策略給底盤速度（本體座標 vx, vy, ω）→ 加速度、輪速限制 → 手臂反解扣掉底盤的貢獻、跟夾爪軌跡 → 手臂角度。
學的好壞：夾爪跟得準、手臂不貼限位、底盤不撞、底盤和手臂平順、段落結束時底盤在站位附近（後面的步驟要從那裡接）。
跟 N²M² 不一樣的地方（要寫明）：障礙用一圈距離表示，不是影像式地圖；夾爪走多快由任務流程決定，不由策略調。"""
import math
import numpy as np
import torch

DT = 0.05
U_LO, U_HI = (-0.20, -0.25, -0.8), (0.35, 0.25, 0.8)         # 跟導航設定相同（本體座標）
A_MAX = (1.5, 1.0, 2.0)
R_W, W_MAX, L_W = 0.05, 5.55, 0.245
V_ARM, TAU = 1.0, 0.105                                      # 手臂命令上限；命令到實際的延遲（s）
AHEAD = (1, 5, 10, 20)                                       # 看夾爪軌跡的第幾步（0.05～1 s 後）
BAHEAD = (10, 20)                                            # 看底盤參考的第幾步
NRAY, RMAX, R_BODY = 24, 2.0, 0.33                           # 一圈距離、最遠、車身半徑
NOBS = 6
NWALL, WPT, R_SEE, HOLD = 2, 8, 0.17, 16                   # 12/30 第二版（v2）：牆＝一排相隔 0.3 m 的小點（主程式給的就是這樣）；看的時候每個點放大到 0.17 m；走完再停穩 16 拍
LEAF_D, LEAF_A0 = 0.40, math.atan2(0.037, 0.80)             # 車中心離門扇至少這麼遠（停止核對的門檻）；手抓的位置比門板多 3.7 cm
QLO = torch.tensor([-6.2, -2.60, -0.061, -6.2, -2.16, -6.2]); QHI = torch.tensor([6.2, 2.60, 5.2, 6.2, 2.16, 6.2])


def wrap(a): return torch.atan2(torch.sin(a), torch.cos(a))


class Chain:
    """跟 gmpc_wb_ramp.FastChain 同一條鏈，整批算夾爪位姿與 Jacobian（世界座標）。"""

    def __init__(self, npz, dev):
        z = np.load(npz); t = lambda k: torch.tensor(z[k], dtype=torch.float32, device=dev)
        self.O, self.ax, self.pri, self.tail = t('O'), t('ax'), z['pri'], t('tail')
        k = self.ax; Z = torch.zeros(len(k), device=dev)
        self.Kx = torch.stack([torch.stack([Z, -k[:, 2], k[:, 1]], -1), torch.stack([k[:, 2], Z, -k[:, 0]], -1), torch.stack([-k[:, 1], k[:, 0], Z], -1)], -2)
        self.K2 = self.Kx @ self.Kx; self.I = torch.eye(3, device=dev)

    def fk(self, q):
        B = q.shape[0]; R = self.I.expand(B, 3, 3); p = torch.zeros(B, 3, device=q.device); cols = []
        for i in range(9):
            Rj = R @ self.O[i, :3, :3]; pj = (R @ self.O[i, :3, 3]) + p; a = Rj @ self.ax[i]; cols.append((a, pj))
            if self.pri[i]: p = pj + a * q[:, i:i + 1]; R = Rj
            else:
                s, c = torch.sin(q[:, i])[:, None, None], torch.cos(q[:, i])[:, None, None]
                R = Rj @ (self.I + s * self.Kx[i] + (1 - c) * self.K2[i]); p = pj
        Re = R @ self.tail[:3, :3]; pe = R @ self.tail[:3, 3] + p; J = torch.zeros(B, 6, 9, device=q.device)
        for i, (a, pp) in enumerate(cols):
            if self.pri[i]: J[:, :3, i] = a
            else: J[:, :3, i] = torch.cross(a, pe - pp, dim=-1); J[:, 3:, i] = a
        return Re, pe, J


def rotlog(R):                                               # 轉動差 → 轉動向量（世界座標）
    c = ((R.diagonal(dim1=-2, dim2=-1).sum(-1) - 1) / 2).clamp(-1 + 1e-6, 1 - 1e-6); th = torch.acos(c)
    v = torch.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    return v * (th / (2 * torch.sin(th)).clamp(min=1e-6))[..., None]


class Env:
    def __init__(self, clips, chain, B, dev='cuda', seed=0, runs=None, obs=True, names=None, mode='abs', w_near=0.6, dr=0, w_sm=0.0, w_fine=0.0, law=1, v2=0, w_db=0.1, leaf=0):
        self.leaf = int(leaf)                                                                    # 12/30：1 ⇒ 門扇放進來（看得到、碰到算撞）
        self.v2 = int(v2); self.drop = 0.1; self.w_db = w_db; self.NO = NOBS + (NWALL * WPT if v2 else 0)
        # 12/30：dr＝1 ⇒ 看到的位置有誤差、底盤和手臂的反應快慢與延遲每段隨機（接上主程式後會抖，原因是訓練時一切完美）；w_sm＝罰底盤命令跳動；w_fine＝獎勵手差 4 mm 內
        self.dr, self.w_sm, self.w_fine = int(dr), w_sm, w_fine
        z = np.load(clips); self.dev, self.B, self.use_obs, self.mode, self.w_near = dev, B, obs, mode, w_near
        t = lambda a, d=torch.float32: torch.tensor(a, dtype=d, device=dev)
        self.Q, self.T = t(z['Q']), t(z['T']); keep = np.ones(len(z['n']), bool)
        if runs is not None: keep &= np.isin(z['run'], runs)
        if names is not None: keep &= np.isin(z['name'], names)
        self.n, self.off = t(z['n'][keep], torch.long), t(z['off'][keep], torch.long); self.name = z['name'][keep]; self.ct = t(self.name == '開門', torch.bool); self.law = law      # law＝1 ⇒ 手臂跟主程式一樣：開門時跟軌跡，其他段直接朝 0.2 秒後的位置伺服（移動中操作的架構）
        self.lk = t(np.select([self.name == '抓門把', np.isin(self.name, ('開門', '關門')), self.name == '回程抓門把'], [1, 2, 3], 0), torch.long)   # 門扇角度：1 關著、2 跟著手、3 開著不動
        # 段落抽樣：每種段落機率一樣（長度、數量不同也不偏）
        w = np.array([1.0 / (self.name == a).sum() for a in self.name]); self.w = t(w / w.sum())
        self.ch = Chain(chain, dev); self.g = torch.Generator(device=dev); self.g.manual_seed(seed)
        self.lo, self.hi = t(U_LO), t(U_HI); self.am, self.dA = t(A_MAX) * DT, t((0.20, 0.20, 0.5)); self.W = t([[0, 1, L_W], [-1, 0, L_W], [0, -1, L_W], [1, 0, L_W]])
        self.qlo, self.qhi = QLO.to(dev), QHI.to(dev); self.ang = torch.arange(NRAY, device=dev) * (2 * math.pi / NRAY)
        self.S = {k: torch.zeros(B, *s, device=dev) for k, s in dict(q=(9,), ub=(3,), ub_p=(3,), va=(6,), va_p=(6,), o=(self.NO, 5), k=(), nz=(3,), u1=(3,), kb=(), ta=()).items()}; self.S['dl'] = torch.zeros(B, dtype=torch.bool, device=dev); self.nzs = t((0.002, 0.002, 0.002))
        self.c = torch.zeros(B, dtype=torch.long, device=dev); self.reset(torch.ones(B, dtype=torch.bool, device=dev))
        self.nobs = self.obs().shape[1]; self.nact = 3

    def u(self, *s): return torch.rand(*s, device=self.dev, generator=self.g)

    def reset(self, m, clip=None):
        n = int(m.sum())
        if not n: return
        self.c[m] = torch.multinomial(self.w, n, replacement=True, generator=self.g) if clip is None else clip
        i = self.off[self.c[m]]; q = self.Q[i].clone()
        q[:, :2] += (self.u(n, 2) - .5) * 0.16; q[:, 2] += (self.u(n) - .5) * 0.3; q[:, 3:] += (self.u(n, 6) - .5) * 0.1      # 起點隨機偏移
        S = self.S; S['q'][m] = q; S['k'][m] = 0
        for k in ('ub', 'ub_p', 'va', 'va_p', 'u1'): S[k][m] = 0
        if self.leaf:                                                                            # 門扇旁邊起步的段落，隨機偏移後太貼門扇的改回原起點
            d_ = self.leaf_d()[m] < LEAF_D + 0.005; q[d_] = self.Q[i][d_]; S['q'][m] = q
        if self.dr: S['nz'][m] = torch.randn(n, 3, device=self.dev, generator=self.g); S['dl'][m] = self.u(n) < 0.5; S['kb'][m] = 0.45 + 0.3 * self.u(n); S['ta'][m] = 0.08 + 0.05 * self.u(n)
        # 障礙（圓：x, y, 半徑, vx, vy）：離起點和站位都留得過去；一半會動
        e = self.Q[i + self.n[self.c[m]] - 1][:, :2]; a = self.Q[i][:, :2]; r = 0.12 + 0.2 * self.u(n, NOBS)
        ph, d = 2 * math.pi * self.u(n, NOBS), R_BODY + 0.08 + r + 1.3 * self.u(n, NOBS); mid = a + (e - a) * self.u(n, 1)
        xy = mid[:, None] + torch.stack([torch.cos(ph), torch.sin(ph)], -1) * d[..., None]
        far = lambda p: (xy - p[:, None]).norm(dim=-1) - r - R_BODY
        ok = (far(a) > 0.06) & (far(e) > 0.06) & (self.u(n, NOBS) < 0.5); mv = self.u(n, NOBS) < 0.4; sp, h = 0.6 * self.u(n, NOBS), 2 * math.pi * self.u(n, NOBS)
        v = torch.stack([torch.cos(h), torch.sin(h)], -1) * (sp * mv)[..., None]
        o = torch.cat([xy, r[..., None], v], -1); o[~ok] = torch.tensor([1e3, 1e3, .1, 0, 0], device=self.dev); 
        if self.v2:                                                                              # 牆：離參考的底盤路線都 0.42 m 以上的點才留
            A = 2 * math.pi * self.u(n, NWALL); nv = torch.stack([torch.cos(A), torch.sin(A)], -1); tv = torch.stack([-nv[..., 1], nv[..., 0]], -1); s_ = (torch.arange(WPT, device=self.dev) - (WPT - 1) / 2) * 0.3
            fr = torch.linspace(0, 1, 9, device=self.dev); pth = torch.stack([self.Q[i + (f * (self.n[self.c[m]] - 1)).long()][:, :2] for f in fr], 1)      # n,9,2
            dw = 0.45 + 0.9 * self.u(n, NWALL); wp = mid[:, None, None] + nv[:, :, None] * dw[..., None, None] + tv[:, :, None] * (s_[None, None, :, None] + 0.15 * (self.u(n, NWALL)[..., None, None] - .5)); wp = wp.reshape(n, -1, 2)
            okw = (torch.cdist(wp, pth).min(-1).values > 0.42) & ((wp - q[:, None, :2]).norm(dim=-1) > 0.42) & (self.u(n, NWALL) < 0.7).repeat_interleave(WPT, 1)
            w_ = torch.cat([wp, torch.full((n, NWALL * WPT, 1), 0.05, device=self.dev), torch.zeros(n, NWALL * WPT, 2, device=self.dev)], -1); w_[~okw] = torch.tensor([1e3, 1e3, .1, 0, 0], device=self.dev); o = torch.cat([o, w_], 1)
        S['o'][m] = o
        if not self.use_obs: S['o'][m] = torch.tensor([1e3, 1e3, .1, 0, 0], device=self.dev)

    def ref(self, k):
        i = self.off[self.c] + torch.minimum((self.S['k'].long() + k), self.n[self.c] - 1); return self.T[i], self.Q[i]

    def leaf_phi(self):
        k = self.lk[self.c]; T = torch.where((k == 3)[:, None, None], self.T[self.off[self.c] + self.n[self.c] - 1], self.ref(0)[0]); return torch.where(k >= 2, torch.atan2(-T[:, 1, 3], T[:, 0, 3]) - LEAF_A0, torch.zeros_like(T[:, 0, 3])), k > 0

    def leaf_d(self):
        """車中心到門扇最近的距離（門軸在原點、長 0.95 m、厚 4 cm，跟停止核對的模型一樣）；沒有門的段落回 9。"""
        ph, on = self.leaf_phi(); q = self.S['q']; c, s = torch.cos(ph), torch.sin(ph); x, y = c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1]
        d = torch.hypot(x - x.clamp(0, 0.95), y - y.clamp(0, 0.04)); return torch.where(on, d, torch.full_like(d, 9.0))

    def rays(self):
        q, o = self.S['q'], self.S['o']
        if self.v2:                                                                              # 看到的：點放大、每拍有一成的點沒被挑到
            o = o.clone(); o[..., 2] = torch.where(o[..., 2] < R_SEE, torch.full_like(o[..., 2], R_SEE), o[..., 2] + 0.08); o[torch.rand(o.shape[:2], device=self.dev, generator=self.g) < self.drop] = torch.tensor([1e3, 1e3, .1, 0, 0], device=self.dev)
        if self.leaf:                                                                            # 門扇：沿長度排 12 個點
            ph, on = self.leaf_phi(); x = torch.linspace(0, 0.95, 12, device=self.dev); p = torch.stack([torch.cos(ph)[:, None] * x, -torch.sin(ph)[:, None] * x], -1); p = torch.where(on[:, None, None], p, torch.full_like(p, 1e3)); o = torch.cat([o, torch.cat([p, torch.full_like(p[..., :1], R_SEE), torch.zeros_like(p)], -1)], 1)
        a = q[:, 2:3] + self.ang; d = torch.stack([torch.cos(a), torch.sin(a)], -1)                      # B,R,2
        c = o[..., :2] - q[:, None, :2]; b = torch.einsum('brk,bok->bro', d, c); cc = (c ** 2).sum(-1)[:, None]; h = o[:, None, :, 2] ** 2 - (cc - b ** 2)
        t = torch.where((h > 0) & (b > 0), b - torch.sqrt(h.clamp(min=0)), torch.full_like(b, RMAX))
        if self.v2:                                                                              # 每道看到的那個障礙物，沿這道方向的速度（往我這邊來＝負）；主程式的追蹤器本來就有給速度
            i = t.argmin(-1); v = o[..., 3:].gather(1, i[..., None].expand(-1, -1, 2)); vr = (v * d).sum(-1); vr = vr + 0.05 * torch.randn(vr.shape, device=self.dev, generator=self.g) * self.dr * (vr != 0); self._vr = torch.where(t.min(-1).values < RMAX, vr, torch.zeros_like(vr)).clamp(-1, 1)
        return t.min(-1).values.clamp(0, RMAX) / RMAX

    def obs(self):
        S = self.S; q = S['q']
        if self.dr:                                                                             # 看到的位置：慢慢飄的誤差（約 2 mm、0.1 度）＋每拍小雜訊
            z_ = lambda *k: torch.randn(*k, device=self.dev, generator=self.g); S['nz'] = 0.95 * S['nz'] + 0.31 * z_(self.B, 3); q = q.clone(); q[:, :3] += (S['nz'] + 0.4 * z_(self.B, 3)) * self.nzs; q[:, 3:] += 0.001 * z_(self.B, 6)
        Re, pe, _ = self.ch.fk(q); c, s = torch.cos(q[:, 2]), torch.sin(q[:, 2]); z, o1 = torch.zeros_like(c), torch.ones_like(c)
        Rb = torch.stack([torch.stack([c, -s, z], -1), torch.stack([s, c, z], -1), torch.stack([z, z, o1], -1)], -2); Rt = Rb.transpose(1, 2)
        pb = torch.cat([q[:, :2], z[:, None]], -1); L = [torch.einsum('bij,bj->bi', Rt, pe - pb), (Rt @ Re)[:, :, :2].reshape(self.B, -1)]
        for k in AHEAD:
            T, _ = self.ref(k); L += [torch.einsum('bij,bj->bi', Rt, T[:, :, 3] - pe) * 3, torch.einsum('bij,bj->bi', Rt, rotlog(T[:, :, :3] @ Re.transpose(1, 2)))]
        for k in BAHEAD:
            _, Qr = self.ref(k); d = Qr[:, :2] - q[:, :2]; L.append(torch.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], wrap(Qr[:, 2] - q[:, 2])], -1) * 3)
        self._ray2 = getattr(self, '_ray', None); self._ray = self.rays(); r0 = self._ray if self._ray2 is None else self._ray2
        r0 = torch.where(S['k'][:, None] == 0, self._ray, r0)                                   # 剛重設的沒有上一圈
        left = (self.n[self.c] - 1 - S['k'].long()).clamp(0, 20)[:, None] / 20.0                # 段落還剩幾拍（1 s 內看得到，跟控制器拿到的參考一樣長）
        return torch.cat(L + [left, q[:, 3:] / 3, S['va'], S['ub'] * 3, self._ray, self._vr if self.v2 else (self._ray - r0) * 10], -1)

    def nav(self):
        """底盤直接追參考的速度（本體座標）：不學時的對照，也是 mode='nav' 的底。"""
        q = self.S['q']; T1 = self.ref(1)[1]; T0 = self.ref(0)[1]; d = T1[:, :3] - T0[:, :3]; er = T0[:, :3] - q[:, :3]; d = torch.cat([d[:, :2], wrap(d[:, 2:3])], -1); er = torch.cat([er[:, :2], wrap(er[:, 2:3])], -1)
        v = d / DT + 1.5 * er; c, s = torch.cos(q[:, 2]), torch.sin(q[:, 2]); return torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]], -1)

    def step(self, act):
        """act 在 [-1, 1]。回傳 obs, 分數, 結束, 資訊。"""
        S = self.S; q = S['q']
        if self.mode == 'nav': u = torch.maximum(torch.minimum(self.nav() + act * self.dA, self.hi), self.lo)       # 導航給的底盤速度＋策略的修正
        else: u = torch.where(act >= 0, act * self.hi, -act * self.lo)                                               # 策略直接給底盤速度（N²M² 的做法）
        u = S['ub'] + (u - S['ub']).clamp(-self.am, self.am)
        w = (u @ self.W.T).abs().max(-1).values / R_W; u = u * (W_MAX / w.clamp(min=W_MAX))[:, None]
        if self.dr: u, S['u1'] = torch.where(S['dl'][:, None], S['u1'], u), u                   # 一半的段落晚一拍才生效
        kb = S['kb'][:, None] if self.dr else 0.6; TAU_ = S['ta'][:, None] if self.dr else TAU
        ub = (1 - kb) * S['ub'] + kb * u                                                           # 執行端的命令斜坡
        c, s = torch.cos(q[:, 2]), torch.sin(q[:, 2]); vb = torch.stack([c * ub[:, 0] - s * ub[:, 1], s * ub[:, 0] + c * ub[:, 1], ub[:, 2]], -1)
        Re, pe, J = self.ch.fk(q); T0, _ = self.ref(0); T1, _ = self.ref(1)
        e = torch.cat([T1[:, :, 3] - pe, rotlog(T1[:, :, :3] @ Re.transpose(1, 2))], -1)
        ff = torch.cat([T1[:, :, 3] - T0[:, :, 3], rotlog(T1[:, :, :3] @ T0[:, :, :3].transpose(1, 2))], -1) / DT
        nu = ff + 4.0 * (e - ff * DT)                                                          # 增益跟 Holistic 那組一樣
        if self.law: T4, _ = self.ref(4); nu = torch.where(self.ct[self.c][:, None], nu, 4.0 * torch.cat([T4[:, :, 3] - pe, rotlog(T4[:, :, :3] @ Re.transpose(1, 2))], -1))
        nu = nu - torch.einsum('bij,bj->bi', J[:, :, :3], vb)
        Ja = J[:, :, 3:]; A = Ja @ Ja.transpose(1, 2) + 1e-4 * torch.eye(6, device=self.dev); qd = torch.einsum('bji,bj->bi', Ja, torch.linalg.solve(A, nu))
        cmd = (qd + TAU * (qd - S['va']) / DT).clamp(-V_ARM, V_ARM); va = S['va'] + (1 - (torch.exp(-DT / TAU_) if self.dr else math.exp(-DT / TAU))) * (cmd - S['va'])
        qn = torch.cat([q[:, :3] + vb * DT, q[:, 3:] + va * DT], -1); lim = torch.maximum(self.qlo + .05 - qn[:, 3:], qn[:, 3:] - self.qhi + .05).max(-1).values
        qn[:, 3:] = torch.maximum(torch.minimum(qn[:, 3:], self.qhi), self.qlo)
        S['o'][..., :2] += S['o'][..., 3:] * DT
        ub_o, va_o = S['ub'].clone(), S['va'].clone(); jb, ja = (ub - ub_o) - (ub_o - S['ub_p']), (va - va_o) - (va_o - S['va_p'])
        S['q'], S['ub_p'], S['ub'], S['va_p'], S['va'] = qn, ub_o, ub, va_o, va; S['k'] += 1
        Re, pe, _ = self.ch.fk(qn); T, Qr = self.ref(0); ep = (T[:, :, 3] - pe).norm(dim=-1); er = rotlog(T[:, :, :3] @ Re.transpose(1, 2)).norm(dim=-1)
        d = ((S['o'][..., :2] - qn[:, None, :2]).norm(dim=-1) - S['o'][..., 2]).min(-1).values - R_BODY; hit = d < 0
        if self.leaf: dl = self.leaf_d() - LEAF_D; hit = hit | (dl < 0)
        db = (Qr[:, :2] - qn[:, :2]).norm(dim=-1); dy = wrap(Qr[:, 2] - qn[:, 2]).abs(); still = S['k'] >= self.n[self.c] - 1; end = S['k'] >= self.n[self.c] - 1 + (HOLD if self.v2 else 0)
        r = 0.3 * torch.exp(-(ep / 0.02) ** 2) + 0.2 * torch.exp(-(ep / 0.1) ** 2) + 0.2 * torch.exp(-(er / 0.1) ** 2) \
            - 2.0 * (jb / self.am).pow(2).mean(-1) * 0.05 - 0.5 * ja.pow(2).mean(-1) - 0.5 * lim.clamp(min=0) - self.w_near * ((0.30 - d).clamp(min=0) / 0.30) ** 2 \
            - self.w_db * db.clamp(max=1) / 0.1 - 0.10 * dy.clamp(max=1)
        if self.leaf: r = r - 0.5 * ((0.02 - dl) / 0.02).clamp(0, 1) ** 2
        if self.w_sm: r = r - self.w_sm * ((ub - ub_o) / self.am).pow(2).mean(-1)
        if self.w_fine: r = r + self.w_fine * torch.exp(-(ep / 0.004) ** 2)
        if self.v2: r = r - still * 1.0 * (ub / self.hi).pow(2).sum(-1).clamp(max=1)                # 到定位了就要停穩（後面要閉爪）
        lost = ep > 0.5; r = r - 10.0 * hit - 10.0 * lost + end * 5.0 * (torch.exp(-(ep / 0.01) ** 2) + torch.exp(-(db / 0.05) ** 2))
        dead = hit | lost
        return r, dead, end & ~dead, dict(ep=ep, er=er, hit=hit, lost=lost, db=db, du=ub - ub_o, ja=ja, jb=jb, d=d)
