#!/usr/bin/env python3
"""P2 背景規劃程序（Codex 20261113_141451 §3：背景規劃只用隔離的模型快照）。執行器在啟動模擬器前 fork（之後模擬器程序不再 fork），
規劃在獨立程序裡算：每個請求自帶完整快照（把手位姿 T_WH0、門角基準、手指開度、T_HE、起點與起始速度、H、目標、是否試末段），
程序內自設模組值，不與控制／掃掠共用任何全域設定。回 (req_id, 密集參考或 None, 可行, 失敗項, 是否末段, 規劃 wall 秒)。
    srv = PlannerServer(); srv.submit(req_id, snap); srv.poll() → 結果或 None"""
import multiprocessing as mp
import time

import numpy as np


def _die_with_parent():
    """父程序死亡（含段錯誤）時本程序收 SIGTERM（Linux prctl PR_SET_PDEATHSIG），避免孤兒程序佔住 Isaac 互斥檢查。"""
    try:
        import ctypes
        import signal
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)
    except Exception:                                                 # noqa: BLE001
        pass


def _serve(conn):
    _die_with_parent()
    import os
    os.environ.setdefault('P2_TERM', '1')
    os.environ.setdefault('P2_FINAL', '1')
    import door_motm_p2 as P2
    WB = P2.WB
    conn.send(('ready',))
    while True:
        try:
            msg = conn.recv()
        except EOFError:
            break
        if msg is None:
            break
        rid, sn = msg
        t0 = time.perf_counter()
        try:
            pr, x_pred_ = sn.get('pred'), None
            if pr is not None:                                        # 12/14 D2_FS_ASYNC_IK：首段預測 IK 在本程序算（與 world_d2_node.submit_first 原路徑同一段程式、同一組輸入）
                import door_ahead_case as CASE                       # fork 前主程序已載入 ⇒ 不重算模組
                q_, b_pred, vw_, Tg_ = np.asarray(pr['q'], float), np.asarray(pr['b_pred'], float), np.asarray(pr['vw'], float), np.asarray(pr['Tg'], float)
                qa_pred, res_ = None, 9.0
                for seed0 in (q_[3:], np.array([-0.354, -0.088, 1.435, -1.421, -0.358, -0.157])):
                    qa_ = np.asarray(seed0, float).copy()
                    for f_ in np.linspace(0.0, 1.0, 7)[1:]:
                        qa_ = CASE.ik(q_[:3] + f_ * (b_pred - q_[:3]), Tg_, qa_)
                    r_ = float(np.linalg.norm(CASE.K.fk(np.r_[b_pred, qa_], 'link_tcp')[:3, 3] - Tg_[:3, 3]))
                    if r_ < res_:
                        qa_pred, res_ = qa_, r_
                    if r_ < 1e-6:
                        break
                x_pred_ = np.r_[b_pred, qa_pred, sn['phi_model']]
                WB.set_model(phi0=sn['phi_model'], finger_q=sn['fq'])
                try:
                    hp = WB.DoorWBOpt(sn['T_WH0'], np.eye(4), x_pred_, sn['goal'], N=2, dt=0.2, T_HE=sn['T_HE'], project_start=False)
                except ValueError as e_:
                    conn.send((rid, None, False, ['pred_ik'], False, time.perf_counter() - t0, dict(pred_ik_fail=True, why=str(e_)[:120], ik_res_m=res_)))
                    continue
                v_pred = np.r_[vw_, 0.0, hp.closure_velocity(x_pred_, np.r_[vw_, 0.0], 0.0), 0.0]
                sn = dict(sn, x0=x_pred_, v0=v_pred)
                ik_ms = (time.perf_counter() - t0) * 1e3
            WB.set_model(phi0=sn['phi_model'], finger_q=sn['fq'])
            out, fin, warm_used = None, False, None
            if sn.get('try_final', True):
                try:
                    ft = P2.plan_final(sn['T_WH0'], sn['T_HE'], sn['x0'], sn['v0'], sn['goal'], sn['fq'], sn['phi_model'])
                except ValueError:
                    ft = None
                if ft is not None and ft[2]['feasible']:
                    out, fin = ft, True
            if out is None:
                wr = sn.get('warm_ref')                                # (Xd, h, σ_s)：已執行參考尾段熱啟（移動中續段）；None＝冷啟
                if wr is not None:
                    out = P2.plan_seg(sn['T_WH0'], sn['T_HE'], sn['x0'], sn['v0'], sn['H'], sn['goal'], sn['fq'], sn['phi_model'], warm=P2.RefWarm(wr[0], wr[1]), t_s=float(wr[2]))
                    warm_used = True
                    if not out[2]['feasible']:                         # 熱啟不可行 ⇒ 照舊再試冷啟（不放寬任何驗收）
                        out2 = P2.plan_seg(sn['T_WH0'], sn['T_HE'], sn['x0'], sn['v0'], sn['H'], sn['goal'], sn['fq'], sn['phi_model'])
                        if out2[2]['feasible']:
                            out, warm_used = out2, False
                else:
                    out = P2.plan_seg(sn['T_WH0'], sn['T_HE'], sn['x0'], sn['v0'], sn['H'], sn['goal'], sn['fq'], sn['phi_model'])
                    warm_used = False
            Xd, h, _ = out[0].dense_reference(4)
            inf_ = dict(warm_used=warm_used, why=out[1]['why'], iters=out[1]['iters'], phi_end_deg=out[2]['phi_end_deg'], min_clear=out[2]['min_clear_m'])
            if x_pred_ is not None:
                inf_.update(x_pred=x_pred_.tolist(), ik_ms=round(ik_ms, 2))
            conn.send((rid, Xd, bool(out[2]['feasible']), out[2]['failed'], fin, time.perf_counter() - t0, inf_))
        except Exception as e:                                        # noqa: BLE001
            conn.send((rid, None, False, ['exception:' + repr(e)[:200]], False, time.perf_counter() - t0, None))


class PlannerServer:
    def __init__(self):
        ctx = mp.get_context('fork')
        self.conn, b = ctx.Pipe()
        self.proc = ctx.Process(target=_serve, args=(b,), daemon=True)
        self.proc.start()
        b.close()
        if not self.conn.poll(120.0) or self.conn.recv() != ('ready',):
            raise RuntimeError('planner server start failed')
        self.busy = None

    def submit(self, rid, snap):
        self.conn.send((rid, snap))
        self.busy = rid

    def poll(self):
        if self.busy is None or not self.conn.poll(0):
            return None
        r = self.conn.recv()
        self.busy = None
        return r

    def close(self):
        try:
            self.conn.send(None)
        except (BrokenPipeError, OSError):
            pass
        self.proc.join(timeout=2.0)
        if self.proc.is_alive():
            self.proc.terminate()
