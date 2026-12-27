#!/usr/bin/env python3
"""非阻塞執行（Howard 11/17 主線第 2 段 C；Codex 20261117 執行契約）：物理不為控制器計算暫停。

控制器（MovingGraspCtrl 等，每物理步呼叫 step、每 NPH 步一個控制拍）放在 fork 的工作程序裡，執行器的物理迴圈獨立推進。
「提前一拍」：
  拍 k（物理步 n_k）執行器送實測快照 q(n_k) 後，立刻繼續執行已提交的名目段 S_k（n_k..n_k+NPH−1 每步的設定點與底盤命令）。
  工作程序以控制器自己的受控對象模型（S.plant_phys_step）把 q(n_k) 沿 S_k 推到 n_{k+1}，在拍 k+1 用預測狀態呼叫控制器，
  再推 NPH−1 步，得名目段 S_{k+1}；停止尾段 tail_{k+1}＝控制器在該拍「候選提交後下一拍起停」（STOP_EXTRAS 的 extra＝1）停止模擬的逐步輸出
  ——該停止模擬本來就是控制器每拍放行候選前驗過的（淨空、限位、停穩）；前 NPH 步必須等於 S_{k+1}（逐值核對，否則視為不一致）。
  控制器已進停止模式時，尾段由工作程序在名目段結束處另做一次停止模擬（e＝0）。
執行器在 n_{k+1}：S_{k+1} 已到、版本相符、從送快照到收到的牆鐘 ≤ 期限 ⇒ 提交並執行；否則執行 tail_k（上一段附帶的已核停止尾段），
  控制器即作廢（它的內部狀態假設了 S_{k+1} 會被執行），照實記為任務中斷。不在晚到後插入結果、不重設管線。
時間：送快照、工作程序開始／完成、執行器收到、提交步分別記（模擬步序號與牆鐘）；計算、通訊、8 步管線延遲分開。"""
import json
import math
import resource as _RU
import multiprocessing as mp
import os
import time

import numpy as np

PHYS = 0.01


GRAV_BIAS = os.environ.get('ARM_GRAV_BIAS', '0') == '1'           # 12/26 下垂估計隨手臂姿勢更新（patch_grav_bias.py）；預設關＝抓門把時量到的值一路用到底


class _GravBias:
    """anchor：抓門把段每次估計值有變就記下（估計值, 當時姿勢的重力）；apply：之後各段把估計值換成「記下的＋重力差／關節剛度」。"""
    def __init__(self):
        self.g = self.b = self.d0 = self.G0 = None
        self.kp = 600.0

    def _G(self, q):
        if self.g is None:
            import door_body_model as _BM
            import door_fast_kin as _FK
            import door_pass_ctrl as _P
            self.g = _FK.FastGravity2(_P.K, _BM.arm_bodies(_P.K))
        return np.asarray(self.g(np.r_[np.zeros(3), np.asarray(q, float)[3:9]]), float) / self.kp

    def anchor(self, ctrl, q):
        am = ctrl.cfg.arm_model
        b = np.asarray(am.bias, float)
        if self.b is None or not np.array_equal(b, self.b):
            self.kp = float(getattr(ctrl, 'joint_kp', self.kp))
            self.b, self.d0, self.G0 = b.copy(), b / np.asarray(am.alpha, float), self._G(q)

    def apply(self, ctrl, q):
        am = ctrl.cfg.arm_model
        am.bias = np.asarray(am.alpha, float) * (self.d0 + self._G(q) - self.G0)


def _plant(S, cfg, q, s_prev, s_next, base):
    """由控制器輸出還原彈出管線的命令並推一步（控制器自己的受控對象模型）。"""
    u = np.r_[np.asarray(base, float), (np.asarray(s_next, float) - np.asarray(s_prev, float)) / PHYS]
    q2, s2 = S.plant_phys_step(q, np.asarray(s_prev, float), u, cfg, 1)
    return q2


_PASS = os.environ.get('D2_PASS', '0') == '1'                     # 開門完成後接穿門段（同一求解器實例）
LATE_RECOVER = os.environ.get('D2_LATE_RECOVER', '0') == '1'      # 12/15 晚到恢復（求解加速續、實機準備）：晚到照播已核尾段，但不作廢控制器——下一拍以實際播放的尾段重設控制器狀態再求解，準時即接回；預設關＝原本（晚到即結束）
LATE_MAX_TICKS = int(os.environ.get('D2_LATE_MAX', '20'))           # 連續恢復上限（拍）；超過 ⇒ 同原本收尾
RECOVER_MODES = ('pass', 'pick')                                     # 先做穿門／取物段（狀態＝設定點、在途管線、上一命令）；開門段（閉鏈）與抓持段之後
_BWP = None
if os.environ.get('B_W_POLICY') or os.environ.get('RL_LOG') or os.environ.get('RL_POLICY') or os.environ.get('RL4') == '1':                                      # 後續研究 B 段落策略：每拍把模式／段落寫給權重倍率包裝（b_weight/weights.py）；未設＝不匯入
    from b_weight import weights as _BWP


def _seg_entry(o, fm=None):
    return dict(arm_target=np.asarray(o['arm_target'], float).copy(), base_twist=np.asarray(o['base_twist'], float).copy(), finger=None if o.get('finger') is None else float(o['finger']),
                ready=bool(o.get('ready')), ready_ver=o.get('ready_ver'), stopped=bool(o.get('stopped')), abort=bool(o.get('abort')), done=bool(o.get('done')))


def _ru_diff(a):
    b = _RU.getrusage(_RU.RUSAGE_THREAD)
    return [b.ru_nvcsw - a.ru_nvcsw, b.ru_nivcsw - a.ru_nivcsw, b.ru_majflt - a.ru_majflt, b.ru_minflt - a.ru_minflt]


def _worker(conn, ctrl, S, nph, phi0, finger0, late_ticks, door=None, builder=None):
    """door＝door_ahead_open.DoorOpenPhase（可選）：抓持 READY 後在本程序內交接給開門執行層，之後同一套提前一拍協定。"""
    _GB = _GravBias()
    try:                                                              # fork 後重建計算池鎖：父程序 fork 當下若有執行緒（預熱的候選串流轉送）握著鎖，子程序會繼承一把永遠不會被釋放的鎖（D2 c21：stream_not_done）
        import door_open_exec_ctrl as _XO
        _n_locked = sum(1 for _l in _XO._POOL_LOCKS.values() if _l.locked())
        _XO._POOL_LOCKS.clear()
        print('[worker] pool_locks_reset locked_at_fork=%d' % _n_locked, flush=True)
    except Exception as _e:                                            # noqa: BLE001
        print('[worker] pool_locks_reset_failed ' + repr(_e)[:200], flush=True)
    try:
        import ctypes
        import signal
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)
    except Exception:                                                 # noqa: BLE001
        pass
    try:                                                              # 取物／抽屜／收納盒控制器先匯入、放置構型先算（s64：第一次在控制拍內匯入＋算 IK ⇒ 往返 267 ms 超期限）
        if os.environ.get('D2_PICK', '0') == '1' and os.environ.get('D2_BIN', '0') == '1':   # 未用收納盒 ⇒ 不預先匯入（與第二十五趟／替身 s59 相同路徑）
            import door_pick_ctrl as _PK0
            if os.environ.get('D2_DRAWER', '0') == '1':
                import door_drawer_ctrl as _DR0                      # noqa: F401
            if getattr(_PK0, 'BIN', False):
                _qp0 = _PK0.RBIN.q_place()
                print('[worker] bin_q_place ' + ('None' if _qp0 is None else str([round(float(x), 4) for x in _qp0[0]])), flush=True)
        if os.environ.get('D2_DOOR_CLOSE', '0') == '1':                # 回程關門控制器先匯入（s86d：控制拍內首次匯入 ⇒ 166 ms 超 150 ms 期限 not_ready）
            import door_close_ctrl as _DC0                           # noqa: F401
            import door_leaf_detect as _DL0                          # noqa: F401
    except Exception as _e:                                            # noqa: BLE001
        print('[worker] preimport_failed ' + repr(_e)[:200], flush=True)
    import gc as _gc
    if os.environ.get('AHEAD_GC_FREEZE') == '1':                      # 執行期最佳化（不改任何判定）：起跑前把既有物件移到永久代，減少第二代回收停頓
        _gc.collect()
        _gc.freeze()
    _gci, _gc_ms = os.environ.get('CTRL_GC_IDLE', '0') == '1', []         # 12/27：1＝關掉自動回收，每拍送出結果後的空檔才做小回收（整批回收一次停 50–100 ms，會落在某一拍中間）
    if _gci:
        _gc.disable()
    import ctrl_rt as _RT
    _RT.bg_stdout(); _RT.lock_memory('控制')                              # 12/27：控制拍不等硬碟（CTRL_LOG_BG、CTRL_MLOCK，預設關）
    seg_prev, s_before, cfg_prev = None, None, None
    mode = 'grasp'
    k_tick, k_open = 0, 0
    _prof_path = os.environ.get('D2_PROFILE')                        # 即時化剖析（替身用；預設關）：cProfile 累積、每 1000 則訊息覆寫一次
    _prof, _n_msg = None, 0
    _prof_mode = os.environ.get('D2_PROFILE_MODE')                   # 只剖析指定模式（如 open）的訊息；其餘時段不開剖析器
    _prof_on = False
    if _prof_path:
        import cProfile
        _prof = cProfile.Profile()
        if not _prof_mode:
            _prof.enable(); _prof_on = True
    while True:
        msg = conn.recv()
        if _prof is not None:
            _n_msg += 1
            if _prof_mode:
                if mode == _prof_mode and not _prof_on:
                    _prof.enable(); _prof_on = True
                elif mode != _prof_mode and _prof_on:
                    _prof.disable(); _prof_on = False; _prof.dump_stats(_prof_path)
                if _prof_on and _n_msg % 200 == 0:
                    _prof.disable(); _prof.dump_stats(_prof_path); _prof.enable()
            elif _n_msg % 1000 == 0:
                _prof.dump_stats(_prof_path); _prof.enable()
        if msg is None:
            if _gci and _gc_ms:
                print('[worker] gc_idle n=%d 中位 %.2f 最大 %.2f ms' % (len(_gc_ms), float(np.median(_gc_ms)), max(_gc_ms)), flush=True)
            break
        op = msg[0]
        if op == 'call':                                              # 同步呼叫控制器方法（交接核對等）；呼叫端自己決定是否在時間帳內
            _, name, args = msg
            try:
                tgt = door if name.startswith('door.') else ctrl
                conn.send(('call', getattr(tgt, name.split('.', 1)[-1])(*args)))
            except Exception as e:                                    # noqa: BLE001
                conn.send(('call_error', repr(e)[:300]))
            continue
        if op == 'build':                                             # D2：交權請求到才建控制器（builder(packet) → 控制器；工作程序內建、不經 fork 傳物件）
            w_b = time.perf_counter()
            try:
                ctrl = builder(msg[1])
                seg_prev, s_before, cfg_prev, mode, k_tick, k_open = None, None, None, getattr(ctrl, 'seg_mode', None) or 'grasp', 0, 0   # seg_mode：B1 段落起點（茶几段＝pass）；沒有＝原本 grasp
                if os.environ.get('AHEAD_GC_FREEZE') == '1':          # 起跑後才建的控制器也移到永久代（同起跑前的凍結；不改判定）
                    _gc.collect()
                    _gc.freeze()
                conn.send(('built', dict(ok=True, ms=round((time.perf_counter() - w_b) * 1e3, 2), ver=msg[1].get('ver'))))
            except Exception as e:                                    # noqa: BLE001
                import traceback
                conn.send(('built', dict(ok=False, err=traceback.format_exc()[-1200:], ver=msg[1].get('ver'))))
            continue
        if op == 'get':
            conn.send(('get', dict({k: getattr(ctrl, k, None) for k in msg[1]}, _mode=mode)))
            continue
        _, snap = msg
        w_start = time.perf_counter()
        c_start, r_start = time.thread_time(), _RU.getrusage(_RU.RUSAGE_THREAD)   # 診斷：本拍 CPU 時間、等待與缺頁次數
        try:
            q = np.asarray(snap['q'], float).copy()
            t_next = float(snap['t_next'])
            if snap.get('door_rebind') is not None and door is not None:  # D2：首段結果到達後隨快照改綁（計入本拍計算時間）
                door.rebind_first(**snap['door_rebind'])
            if snap.get('nav_in') is not None and ctrl is not None:  # 單一控制器：導航前端本拍輸入（參考、障礙物、設定）
                ctrl.nav_in = snap['nav_in']
            if snap.get('arm_hist') is not None and mode == 'grasp' and hasattr(ctrl, 'bias_obs_update'):   # 偏置觀測（只用實測快照；同一快照只更新一次）
                ctrl.bias_obs_update(snap['arm_hist'])
            pa_ = snap.get('pick_app')
            if pa_ is not None and _BWP is not None and (getattr(_BWP, 'SPEED_ON', False) or getattr(_BWP, '_RL4', None) is not None):   # 12/18 rl_4 抓取決策   # 12/16 RL_SPEED：抓取點／抓取線速度裁到 RL 底盤速度比例（選位最高檔是上限）
                pa_ = _BWP.speed_packet(pa_)
            if pa_ is not None and mode == 'pass' and pa_.get('kind', 'cyl') == 'cyl':   # 取物：監督送取物封包 ⇒ 同一拍換取物控制器（同一 mpc、承接狀態，不停車）
                import door_pick_ctrl as _PK
                ctrl = _PK.TablePickCtrl(ctrl, float(t_next), pa_)
                mode = 'pick'
                ctrl._ev_sent = 0
            elif pa_ is not None and mode == 'pass' and pa_.get('kind') == 'drawer':   # 開抽屜（Howard 11/18）：同一拍換抽屜控制器（同一 mpc、承接狀態）
                import door_drawer_ctrl as _DR
                ctrl = _DR.DrawerCtrl(ctrl, float(t_next), pa_)
                mode = 'pick'
                ctrl._ev_sent = 0
            elif pa_ is not None and mode == 'pick' and pa_.get('kind') == 'drawer' and getattr(ctrl, 'binned', False) and getattr(ctrl, 'phase', None) == 'RETURN':   # 串接（Howard 11/19）：圓柱已放盒、收臂完成 ⇒ 同一拍換抽屜控制器（同一 mpc、承接狀態）
                import door_drawer_ctrl as _DR
                ctrl = _DR.DrawerCtrl(ctrl, float(t_next), pa_)
                ctrl._ev_sent = 0
            elif pa_ is not None and mode == 'pick' and pa_.get('kind') == 'door_close' and getattr(ctrl, 'binned', False) and getattr(ctrl, 'phase', None) == 'RETURN' and getattr(ctrl, 'door_end', None) is not None:   # 回程關門（Howard 11/19）：同一拍換關門控制器
                import door_close_ctrl as _DC
                ctrl.face_xy = ctrl._turn_yaw = None
                ctrl = _DC.DoorCloseCtrl(ctrl, float(t_next), pa_)
                ctrl._ev_sent = 0
            elif pa_ is not None and mode == 'pick' and pa_.get('kind') == 'face':   # 12/26 原地轉向某點（監督：停在門前還沒看到門扇）
                ctrl.face_xy, ctrl._face_b = [float(x_) for x_ in pa_['xy']], None
            elif pa_ is not None and mode == 'pick' and pa_.get('kind') == 'path_ext' and hasattr(ctrl, 'path_ext'):   # 依導航路徑的移動中抓取：經過方向／速度（監督線上算）
                ctrl.path_ext(pa_, float(t_next))
            elif pa_ is not None and mode == 'pick' and pa_.get('kind') in ('observe', 'marker', 'dr_close', 'dr_close_vis', 'dr_push') and hasattr(ctrl, 'next_app'):   # 抽屜任務下一段（觀察位／夾筆）
                ctrl.next_app(pa_, float(t_next))
            if snap.get('pick_upd') is not None and mode == 'pick' and hasattr(ctrl, 'retarget'):   # 邊走邊更新抓取點（監督節點持續看相機）
                ctrl.retarget(snap['pick_upd'])
            if snap.get('obj_detached') and mode == 'pick' and getattr(ctrl, 'obj_release', False):   # 車尾收納盒：執行端解除夾爪↔物體連接的回報（只對發出請求的控制器）
                ctrl.obj_detached = True
            if snap.get('dr_unbound') and mode == 'pick' and hasattr(ctrl, 'dr_unbound'):   # 抽屜：執行端解除夾爪↔抽屜連接的回報
                ctrl.dr_unbound = True
            if snap.get('unbound') and mode == 'pass':                # 穿門段：執行端解綁生效回報
                ctrl.unbound = True
            if snap.get('door_bound2') and mode == 'pick' and hasattr(ctrl, 'door_bound'):   # 回程關門：門扇綁定生效
                ctrl.door_bound = True
            if snap.get('door_unbound2') and mode == 'pick' and hasattr(ctrl, 'door_bound') and getattr(ctrl, 'release', False):   # 回程關門：解綁生效
                ctrl.unbound = True
            if snap.get('app_start') is not None and ctrl is not None and mode == 'grasp':   # 接近開始（觀測觸發）：剖面自本段起點起算；估計換成融合估計（重設融合）
                ap_ = dict(snap['app_start'])
                T_ref_ = np.asarray(ap_.pop('T_ref'), float); ver_ = int(ap_.pop('ref_ver', 1)); tobs_ = float(ap_.pop('t_obs_rel', 0.0))
                ap_.update(t0=float(t_next), T_rel0=None, b0=None)
                ctrl.app_prof = ap_
                ctrl.sched['hold_s'], ctrl.sched['ins_s'] = float(t_next), float(ap_['T'])
                ctrl.est_fn = (lambda t, _T=T_ref_, _v=ver_, _r=tobs_: (_T.copy(), _v, _r))
                ctrl.frames, ctrl.T_est, ctrl.est_ver = {}, None, None
            phi = float(snap.get('phi', phi0))
            fm = snap.get('finger', finger0)
            if ctrl is not None:
                ctrl._q_meas = np.asarray(q, float).copy()            # 實測狀態（預測前）：固定橫桿閉爪門檻／瞄準補償用（預測模型無重力下垂；Isaac 86／94 把手閉爪時實測 TCP 低 5 mm）
            if GRAV_BIAS and ctrl is not None:                         # 在預測之前更新：本拍的預測、求解、尾段都用同一個估計
                if mode == 'grasp':
                    _GB.anchor(ctrl, q)
                elif mode in ('pass', 'pick') and _GB.d0 is not None:
                    _GB.apply(ctrl, q)
            if mode == 'open' and fm is not None and np.isfinite(np.asarray(fm, float)).all():   # 開門段：兩指實測開度同步進淨空／候選／停止尾段核對（Codex 第十趟）
                import door_wbopt as _WB
                _WB.FINGER_Q = (float(fm[0]), float(fm[1]))
            if snap.get('first'):                                     # 初始化：第一段以實測狀態在 n_0 直接算（執行器尚未起跑）
                qp = q
                s_cur = np.asarray(ctrl.s, float).copy()
                if door is not None and getattr(door, 'pre_k2', False):
                    door.prerequest()                                 # 第一個續段資料已齊 ⇒ 抓持段起點即送規劃程序
            elif snap.get('resync') is not None and mode in RECOVER_MODES:   # 晚到恢復：上一段沒被執行，實際播的是已核尾段 ⇒ 依尾段前推，並把控制器的設定點／在途管線／上一命令改成實際值
                rs_ = snap['resync']
                D_ = len(ctrl.pipe)
                R_ = np.asarray(rs_['rows'], float).reshape(-1, 9)
                if len(R_) == 0:
                    R_ = np.r_[np.asarray(rs_['s0'], float), np.zeros(3)][None, :]
                if len(R_) < nph + D_:                                # 尾段播完 ⇒ 停在最後一列（底盤 0）
                    last_ = np.r_[R_[-1, :6], np.zeros(3)]
                    R_ = np.r_[R_, np.tile(last_, (nph + D_ - len(R_), 1))]
                qp, s_cur = q, np.asarray(rs_['s0'], float).copy()
                pb = snap.get('pipe_base')
                for j in range(nph):
                    bt_ = R_[j, 6:9] if (pb is None or pb[j] is None) else np.asarray(pb[j], float)
                    qp = _plant(S, ctrl.cfg, qp, s_cur, R_[j, :6], bt_)
                    s_cur = R_[j, :6].copy()
                prev_, P_ = R_[nph - 1, :6], []
                for r_ in R_[nph:nph + D_]:
                    P_.append(np.r_[r_[6:9], (r_[:6] - prev_) / PHYS]); prev_ = r_[:6]
                ctrl.s, ctrl.pipe = s_cur.copy(), P_
                ctrl.u_last, ctrl.u_prev = P_[-1].copy(), P_[-1].copy()
                ctrl.u_from_base, ctrl.ramp_j = P_[-1][:3].copy(), nph
                if pb is not None:
                    for i_ in range(min(len(ctrl.pipe), len(pb) - nph)):
                        if pb[nph + i_] is not None:
                            ctrl.pipe[i_] = np.r_[np.asarray(pb[nph + i_], float), np.asarray(ctrl.pipe[i_], float)[3:]]
                if hasattr(ctrl, '_ev'):
                    ctrl._ev('late_resync', i0=int(rs_.get('i0', 0)), n_late=int(rs_.get('n_late', 0)))
            else:                                                     # 沿已提交的 S_k 預測到 n_{k+1}（用產生 S_k 的那個控制器的受控對象模型）
                qp = q
                s_cur = s_before.copy()
                pb = snap.get('pipe_base')                            # B（Codex 150510）：執行器已知的實際底盤（安全鏈放行值，依提案生效步＋拍內斜坡）覆蓋預測：本拍 nph 步＋控制器在途管線
                for j in range(nph):
                    bt_ = seg_prev[j]['base_twist'] if (pb is None or pb[j] is None) else np.asarray(pb[j], float)
                    qp = _plant(S, cfg_prev, qp, s_cur, seg_prev[j]['arm_target'], bt_)
                    s_cur = np.asarray(seg_prev[j]['arm_target'], float)
                if pb is not None and getattr(ctrl, 'pipe', None) is not None:
                    for i_ in range(min(len(ctrl.pipe), len(pb) - nph)):
                        if pb[nph + i_] is not None:
                            ctrl.pipe[i_] = np.r_[np.asarray(pb[nph + i_], float), np.asarray(ctrl.pipe[i_], float)[3:]]
            if hasattr(ctrl, 'init_app_rel'):
                ctrl.init_app_rel(qp)
            if k_tick in late_ticks:                                  # 核對用：注入延遲（模擬計算晚到）
                time.sleep(late_ticks[k_tick])
            if mode == 'open' and ('o%d' % k_open) in late_ticks:      # 開門段第 k_open 拍（交接後起算）
                time.sleep(late_ticks['o%d' % k_open])
            events, o0, bind = [], None, None
            if mode == 'grasp' and door is not None and ctrl.ready_now and ctrl.ready_ver is not None and ctrl.stop is None:
                ex, o0, hrec = door.handover(ctrl, qp, t_next)        # 試跑即正式：通過 ⇒ 第一步已算完
                events.append(hrec)
                print('[worker] handover_rec ' + json.dumps(hrec, default=str)[:1500], flush=True)   # 診斷（晚到結果會被丟棄，事件看不到）
                if False:   # 診斷：停法工作程序遲到結果的實際模擬耗時
                    _cs = door.g2['cstop']
                    for _w in range(_cs.n):
                        _r = _cs.collect(_cs.ver, 10.0, w=_w)
                        print('[worker] cstop_late w%d %s' % (_w, None if _r is None else json.dumps(dict(ok=_r['ok'], why=_r['why'], n_ticks=_r['n_ticks'], sim_ms=_r['sim_ms']), default=str)), flush=True)
                    print('[worker] first_ref n=%d h=%s' % (len(door.first['o'].Xd) if hasattr(door.first.get('o'), 'Xd') else -1, getattr(door.first.get('o'), 'h', None)), flush=True)
                if ex is not None:
                    ex.bias_obs = dict(log=list(getattr(ctrl, 'bias_log', None) or [])[-400:], bias_handover=np.asarray(ctrl.cfg.arm_model.bias, float).tolist())   # 偏置觀測紀錄（閉爪即凍結；承接到開門）
                    ctrl, mode = ex, 'open'
                    bind = dict(T_EH=ex.T_EH.copy(), ang_bind=float(ex.ang_bind), phi_bind=float(ex.phi_bind))
            if mode == 'open' and o0 is None:
                phi_p = ctrl.phi_of(qp)[0]                            # 綁定中：門角由預測構型反算（控制器自己的理想閉鏈模型）
                ctrl, o0, ev_ = door.pre_tick(ctrl, t_next, qp, phi_p)
                events += ev_
            if _BWP is not None:
                _BWP.CTX['mode'], _BWP.CTX['phase'] = mode, getattr(ctrl, 'phase', None)
                _cn = type(ctrl).__name__                             # 12/16 分任務查表（B_W_OBJ_ONLY）：取物控制器夾的是物品（圓柱／筆）還是把手（抽屜把手／回程門把）
                if getattr(_BWP, 'SPEED_ON', False):
                    _BWP.speed_live(ctrl)                             # 12/17 抓取點速度上限每拍依目前 RL 底盤比例重算
                _BWP.CTX['obj'] = 'cyl' if _cn == 'TablePickCtrl' else (('marker' if getattr(ctrl, 'task', None) == 'marker' else 'handle') if _cn == 'DrawerCtrl' else ('handle' if _cn == 'DoorCloseCtrl' else None))
            seg, qj, sj = [], qp.copy(), s_cur.copy()
            prop = None
            if mode in ('grasp', 'pass', 'pick'):
                ctrl._rec_tail = {1: []}
            elif o0 is None:
                ctrl._cand_out = None
            for j in range(nph):
                if j == 0 and o0 is not None:
                    o = o0
                elif mode == 'open':
                    o = ctrl.step(t_next + j * PHYS, qj.copy(), ctrl.phi_of(qj)[0])
                elif mode == 'pick':
                    o = ctrl.step(t_next + j * PHYS, qj.copy(), phi, finger_meas=fm, finger_force=snap.get('finger_force'))
                else:
                    o = ctrl.step(t_next + j * PHYS, qj.copy(), phi, finger_meas=fm)
                seg.append(_seg_entry(o))
                if j == 0:                                            # 本拍提案（進管線的拍命令）：發 /cmd_vel_grasp 供安全鏈放行核對
                    prop = np.asarray(ctrl.u_last[:3], float).copy()
                qj = _plant(S, ctrl.cfg, qj, sj, seg[-1]['arm_target'], seg[-1]['base_twist'])
                sj = seg[-1]['arm_target']
            tail, tail_src, mism = None, None, None
            if mode == 'open' and _PASS and bool(getattr(ctrl, 'done', False)):   # 開門完成 ⇒ 同一求解器實例接放手→退出→收臂→穿門（Codex 193621）；本段（開門執行層最後一段）的尾段由新控制器自段末狀態產生
                import door_pass_ctrl as _DP
                ctrl = _DP.DoorPassCtrl(ctrl, t_next + nph * PHYS, qj.copy(), ctrl.phi_of(qj)[0])
                mode = 'pass'
                events += [dict(e_) for e_ in ctrl.events]
            if mode == 'open':
                tail, tail_src, mism = door.tail(ctrl, seg, qj, nph)
            else:
                rec = ctrl._rec_tail.get(1) or []
                ctrl._rec_tail = None
                if ctrl.stop is None and len(rec) >= nph:
                    mism = max(max(float(np.abs(rec[j][0] - seg[j]['arm_target']).max()), float(np.abs(rec[j][1] - seg[j]['base_twist']).max())) for j in range(nph))
                    if mism <= 1e-9:
                        tail, tail_src = [(a.copy(), b.copy()) for a, b in rec[nph:]], 'candidate_extra1'
                if tail is None and getattr(ctrl, 'tail_cert_mode', False):
                    tail_src = 'none_cert_mode'                       # 尾段證書模式（Codex 20261117_023209）：不補生未經完整淨空掃掠的 e＝0 尾段；沒有合格新證書 ⇒ 不提交、執行器沿用上一份已核尾段
                elif tail is None and mode == 'grasp' and ctrl.stop is not None and getattr(ctrl, 'stop_ok', None):
                    tail_src = 'grasp_stopped_settled'               # 抓持段受控停止且已停穩：不再提交新段 ⇒ 執行器播完已核尾段 ⇒ 停穩驗收收尾（第七趟空跑到 89 s）
                elif tail is None and mode in ('pass', 'pick') and getattr(ctrl, 'finished', False):
                    tail_src = 'pass_finished'                       # 穿門段已停穩：不再提交新段（執行器播完已核尾段後停穩驗收）
                elif tail is None and ctrl.abort is None:             # 停止模式（或候選尾段不一致）：在名目段結束處另做停止模擬
                    rt = {0: []}
                    ctrl._rec_tail = rt
                    try:
                        _, vtr, _ = ctrl._stop_traj(qj, ctrl.u_last, 0, ctrl.ramp_j, ctrl.u_from_base)
                    finally:
                        ctrl._rec_tail = None
                    if vtr is None and rt[0]:
                        tail, tail_src = [(a.copy(), b.copy()) for a, b in rt[0]], 'explicit_stop_e0'
            seg_prev, s_before, cfg_prev = seg, s_cur.copy(), ctrl.cfg    # 下一拍預測：由 S_{k+1} 之前的設定點沿 S_{k+1} 推
            parts = None
            if mode == 'grasp' and getattr(ctrl, 'tick_log', None):      # 診斷：抓持控制器本拍耗時與計算池最近一次分項
                tl = ctrl.tick_log[-1]
                pm = ctrl.pool_ms[-1] if getattr(ctrl, 'pool_ms', None) else None
                parts = dict(tick_ms=round(float(tl[1]), 2), phase=getattr(ctrl, 'phase', None), pool=pm if not isinstance(pm, dict) else {k_: round(float(v_), 2) for k_, v_ in pm.items() if isinstance(v_, (int, float))})
                if getattr(ctrl, '_park_hold_arm', None) is not None or getattr(getattr(ctrl, 'app_prof', None), 'get', lambda k_: None)('park_ok') is not None:   # 嚴格停車診斷：本拍是否在等底盤停穩
                    parts['park_hold'] = bool(getattr(ctrl, '_park_hold_arm', False))
                if getattr(ctrl, '_prof', None) is not None:          # AHEAD_PROF：本段（5 步）各方法累計 ms
                    parts['prof'] = {k_: round(v_, 2) for k_, v_ in ctrl._prof.items()}
                    ctrl._prof = {}
            if mode == 'open':                                        # 診斷：控制器本拍各分項（ms）與工作程序額外開銷
                parts = {k_: round(float(getattr(ctrl, k_)[-1]), 2) for k_ in ('tick_ms', 'solve_ms', 'sweep_ms', 'cl_ms', 'cand_ms', 'mon_ms') if getattr(ctrl, k_, None)}
                parts['cand'] = getattr(ctrl, '_cand_diag', None)
                parts['shield_min'] = None if door is None or not math.isfinite(getattr(door, 'shield_min', float('inf'))) else round(float(door.shield_min), 4)   # 累計最小 Shield 約束殘差（m/s）
                parts['qp'] = [round(float(x), 2) for x in ctrl.qp_log[-1]] if getattr(ctrl, 'qp_log', None) else None   # t、已停止、前置、mpc.solve、組裝、GI、OSQP、求解器(0=gi/1=osqp)
                ql_ = getattr(ctrl, 'qp_log', None) or []
                parts['qp_all'] = [[round(float(x), 2) for x in r_] for r_ in ql_[getattr(ctrl, '_qp_n0', 0):]]   # 本拍新增的全部 QP 紀錄（欄 1＝已停止旗標：0 名目求解、1 停止求解；Codex 20261117_184057）
                ctrl._qp_n0 = len(ql_)
                st_ = getattr(ctrl, 'stop', None)
                if st_:
                    parts['stop_first'] = {k_: str(v_)[:300] for k_, v_ in st_.items() if k_ != 'escalations'}   # 首個拒絕原因
                    parts['stop_escalations'] = [{k_: str(v_)[:200] for k_, v_ in e_.items()} for e_ in (st_.get('escalations') or [])]   # 後續升級
            out = dict(ver=snap['ver'], seg=seg, prop=prop, tail=tail, tail_src=tail_src, tail_mismatch=mism, w_start=w_start, w_done=time.perf_counter(), cpu_ms=round((time.thread_time() - c_start) * 1e3, 2), nivcsw=_ru_diff(r_start), mode=mode, bind=bind, events=events, parts=parts, gc_n=_gc.get_count()[2] if _gc else None,
                       stop=ctrl.stop, abort=ctrl.abort, done=bool(getattr(ctrl, 'done', False)), phase=getattr(ctrl, 'phase', None), k_tick=k_tick, q_pred=qp.tolist(),
                       sigma=float(getattr(ctrl, 'sigma', float('nan'))) if mode == 'open' else None, stop_mode=getattr(ctrl, 'stop_mode', None) if mode == 'open' else None,
                       release=bool(getattr(ctrl, 'release', False)) if mode == 'pass' else False,
                       attach=bool(getattr(ctrl, 'attach', False)) if mode == 'pick' else False,
                       dr_attach=bool(getattr(ctrl, 'dr_attach', False)) if mode == 'pick' else False,
                       dr_release=bool(getattr(ctrl, 'dr_release', False)) if mode == 'pick' else False,
                       obj_release=bool(getattr(ctrl, 'obj_release', False) and not getattr(ctrl, 'obj_detached', False)) if mode == 'pick' else False,
                       door_bind2=bool(getattr(ctrl, 'door_bind', False)) if mode == 'pick' else False,
                       door_release2=bool(getattr(ctrl, 'release', False) and hasattr(ctrl, 'door_bound')) if mode == 'pick' else False,
                       q_open=float(getattr(ctrl, 'q_open', 0.0)) if mode == 'pick' else None)
            if mode in ('pass', 'pick'):                              # 穿門／取物段事件（本拍新增）
                n_ev = getattr(ctrl, '_ev_sent', 0)
                out['events'] = (out.get('events') or []) + [dict(e_) for e_ in ctrl.events[n_ev:] if e_.get('what') != 'pass_start']
                ctrl._ev_sent = len(ctrl.events)
            if tail is not None:                                      # 尾段打包成單一陣列（每列＝設定點 6＋底盤命令 3），減少傳輸
                out['tail'] = np.array([np.r_[a_, b_] for a_, b_ in tail], float)
            conn.send(('seg', out))
            if _gci:
                w_g = time.perf_counter(); _gc.collect(1); _gc_ms.append((time.perf_counter() - w_g) * 1e3)
                if len(_gc_ms) % 1000 == 0:
                    print('[worker] gc_idle n=%d 中位 %.2f 最大 %.2f ms' % (len(_gc_ms), float(np.median(_gc_ms)), max(_gc_ms)), flush=True)
            if mode == 'grasp' and door is not None and ctrl.ready_now and ctrl.ready_ver is not None and ctrl.stop is None and ctrl.abort is None:
                _pb = door.prebuild(ctrl, qj)                         # 空檔預建（下一快照到達前）；交接拍再以該拍預測構型重設依賴構型的兩項
                print('[worker] prebuild_ms %s at k_tick %s' % (_pb, k_tick), flush=True)
        except Exception as e:                                        # noqa: BLE001
            import traceback
            conn.send(('error', dict(ver=snap.get('ver'), err=traceback.format_exc()[-1500:])))
        k_tick += 1
        if mode == 'open':
            k_open += 1


class AheadRunner:
    """執行器端：持有工作程序、已提交段、尾段、時間帳。"""

    def __init__(self, ctrl, S, nph, deadline_ms=50.0, phi0=0.0, finger0=None, late_ticks=None, door=None, builder=None):
        ctx = mp.get_context('fork')
        self.conn, c2 = ctx.Pipe()
        self.proc = ctx.Process(target=_worker, args=(c2, ctrl, S, nph, phi0, finger0, dict(late_ticks or {}), door, builder), daemon=True)
        self.proc.start()
        c2.close()
        self.nph, self.deadline_ms = nph, float(deadline_ms)
        self.ver, self.pending, self.seg, self.tail, self.tail_i, self.mode = 0, None, None, None, 0, 'init'
        self.log, self.n_commit, self.late = [], 0, None
        self.j = 0                                                    # 目前段內步序
        self.got = None                                               # 已收到但尚未到提交步的結果（tag, out, 收到牆鐘）
        self.early, self.accepted = False, None                       # early：結果到達即提交（預設關）；accepted＝(結果, 提交步)
        self.last = None                                              # 最近一次已提交結果的摘要（mode、bind、done、stop…）
        self.rec_n, self.n_recovered, self.late_log, self.stale_events, self.last_arm = 0, 0, [], [], None   # 晚到恢復：本次連續晚到拍數、已接回次數、晚到紀錄、遲到結果的事件、上一步輸出的手臂設定點
        self.events = []

    def start_rx(self):
        """ROS 執行器用：獨立接收執行緒，結果一到就記收到牆鐘（主迴圈只在物理步才輪詢會把收到時刻量化到步）。之後不可再用 call()/get()。"""
        import threading
        self._rx_lock, self._rx_stop = threading.Lock(), False

        def _loop():
            while not self._rx_stop:
                try:
                    if not self.conn.poll(0.02):
                        continue
                    tag, out = self.conn.recv()
                except (EOFError, OSError):
                    break
                t_ = time.perf_counter()
                with self._rx_lock:
                    if tag == 'built':
                        self.built = out
                    elif LATE_RECOVER and tag == 'seg' and out.get('ver', 0) < self.ver:   # 晚到恢復：已被新快照取代的遲到結果 ⇒ 只收事件（不放進盒子，免得蓋掉／被當成本拍結果）
                        self.stale_events += [dict(e_) for e_ in (out.get('events') or [])]
                    elif tag in ('seg', 'error'):
                        self._rx_box = (tag, out, t_)
        self._rx_box = None
        self._rx = threading.Thread(target=_loop, daemon=True)
        self._rx.start()

    def tail_props(self, tail, d_steps):
        """尾段的逐拍提案：第 m 拍（尾段起點後 m·NPH 步）的拍命令在其斜坡末步（j＝NPH−1）進管線、D 步後出現在尾段輸出 ⇒ u_m＝tail[m·NPH＋NPH−1＋D] 的底盤分量。"""
        out, m = [], 0
        while m * self.nph + self.nph - 1 + d_steps < len(tail):
            out.append(np.asarray(tail[m * self.nph + self.nph - 1 + d_steps][6:9], float).copy())
            m += 1
        return out

    def _send(self, q, t_next, n_send, first=False, phi=None, finger=None):
        self.ver += 1
        snap = dict(ver=self.ver, q=np.asarray(q, float).tolist(), t_next=float(t_next), first=first)
        if phi is not None:
            snap['phi'] = float(phi)
        if finger is not None:
            snap['finger'] = finger
        if getattr(self, 'extra', None):                              # D2：下一拍快照附帶的資料（如首段改綁），送出即清
            snap.update(self.extra); self.extra = None
        self.pending = dict(ver=self.ver, n_send=int(n_send), w_send=time.perf_counter())
        self.conn.send(('tick', snap))

    def prepare_takeover(self, packet, q_pred, t_h, n_h, phi=None, finger=None):
        """D2（Codex 20261117 交權契約）：非阻塞準備。工作程序以 packet 建控制器、用預測的接手狀態 q_pred 算接手拍 n_h 的第一段＋尾段。
        只送出、不等；結果由 poll()／接收執行緒收下。之後在 n_h 呼叫 commit_takeover()。"""
        self.conn.send(('build', packet))
        self.ver += 1
        snap = dict(ver=self.ver, q=np.asarray(q_pred, float).tolist(), t_next=float(t_h), first=True)
        if phi is not None:
            snap['phi'] = float(phi)
        if finger is not None:
            snap['finger'] = finger
        self.pending = dict(ver=self.ver, n_send=int(n_h), w_send=time.perf_counter(), takeover=True)
        self.mode, self.took = 'prep', None
        self.conn.send(('tick', snap))
        return self.ver

    def commit_takeover(self, n_h, extra_ok=True, why_not=None, wait_ok=False):
        """在接手步 n_h（套用本步輸出之前）呼叫：第一段結果已到、計算 ≤ 期限、附尾段、無中止，且呼叫端的前綴／版本／狀態驗收（extra_ok）成立 ⇒ 原子切換為名目；
        否則 mode＝'nack'（遲到結果之後丟棄），回 (ok, 紀錄)。wait_ok＝True 且結果尚未到：不判 nack、保留待收（呼叫端順延；只用於交權前整機靜止的起點交權）。"""
        rec = dict(n=int(n_h), kind='takeover')
        self.poll()
        if wait_ok and self.got is None and self.pending is not None:
            rec.update(ok=False, why='waiting')
            return False, rec
        got, self.got = self.got, None
        p = self.pending
        ok = False
        if got is not None and got[0] == 'seg' and p is not None and got[1]['ver'] == p['ver']:
            o = got[1]
            comp = (o['w_done'] - o['w_start']) * 1e3
            rec.update(compute_ms=round(comp, 2), wall_since_request_ms=round((got[2] - p['w_send']) * 1e3, 2), tail_src=o['tail_src'], abort=o['abort'])
            rec.update(stop=o.get('stop'), phase=o.get('phase'))   # 診斷：交權首拍控制器是否已進停止
            ok = bool(extra_ok and comp <= self.deadline_ms and o['seg'] is not None and o['abort'] is None and o['tail'] is not None)
            if ok:
                self.seg, self.tail, self.tail_i, self.mode, self.j = o['seg'], o['tail'], 0, 'nominal', 0
                self.prop0 = None if o.get('prop') is None else np.asarray(o['prop'], float).copy()
                self.n_commit += 1
        else:
            rec['why'] = 'not_ready' if got is None else ('error:' + str(got[1])[-1600:] if got[0] == 'error' else 'version_mismatch')
        if not ok:
            rec.setdefault('why', why_not or ('extra_check' if not extra_ok else 'deadline_or_tail'))
            self.mode, self.seg = 'nack', None
        self.pending = None
        rec['ok'] = ok
        self.log.append(rec)
        return ok, rec

    def start(self, q, t0, phi=None, finger=None, timeout=5.0):
        """初始化（執行器起跑前）：第一段以實測狀態直接算。"""
        self._send(q, t0, 0, first=True, phi=phi, finger=finger)
        if not self.conn.poll(timeout):
            raise RuntimeError('ahead worker init timeout')
        tag, out = self.conn.recv()
        if tag != 'seg':
            raise RuntimeError('ahead worker init error: ' + str(out)[:800])
        self.pending = None
        if out.get('abort') is not None or out.get('tail') is None or out.get('seg') is None:   # 起始放行條件（Codex 20261117_003351）：首段無中止、附已核尾段才進名目
            self.mode = 'start_rejected'
            self.log.append(dict(kind='init', ver=out['ver'], ok=False, abort=out.get('abort'), tail_src=out.get('tail_src')))
            return out
        self.seg, self.tail, self.tail_i, self.mode, self.j = out['seg'], out['tail'], 0, 'nominal', 0
        self.prop0 = None if out.get('prop') is None else np.asarray(out['prop'], float).copy()
        self.log.append(dict(kind='init', ver=out['ver'], tail_src=out['tail_src'], compute_ms=round((out['w_done'] - out['w_start']) * 1e3, 2)))
        return out

    def poll(self):
        """每個物理步呼叫：結果一到就收下並記收到時刻（不等拍邊界）。接收執行緒模式下從其盒子取。"""
        if getattr(self, '_rx', None) is not None:
            if self.pending is not None and self.got is None:
                with self._rx_lock:
                    if self._rx_box is not None:
                        b_ = self._rx_box
                        if LATE_RECOVER and b_[0] == 'seg' and b_[1].get('ver', 0) < self.pending['ver']:   # 晚到恢復：前一份遲到結果（已改播尾段、不提交）⇒ 只收事件
                            self.stale_events += [dict(e_) for e_ in (b_[1].get('events') or [])]
                            self._rx_box = None
                        else:
                            self.got, self._rx_box = b_, None
            return
        lp = getattr(self, 'late_pending', None)
        if self.pending is None and lp is not None and getattr(self, '_rx', None) is None:   # 晚到回覆：只供診斷（派工→開始、計算、收回），不補提交（Codex 筆電裁定）
            while self.conn.poll(0):
                tag, out = self.conn.recv()
                if tag == 'seg' and out.get('ver') == lp['ver']:
                    w_now = time.perf_counter()
                    diag = dict(ver=lp['ver'], n_send=lp['n_send'], dispatch_to_start_ms=round((out['w_start'] - lp['w_send']) * 1e3, 2), compute_ms=round((out['w_done'] - out['w_start']) * 1e3, 2),
                                arrive_ms=round((w_now - lp['w_send']) * 1e3, 2), committed=False, parts=out.get('parts'), mode=out.get('mode'))
                    if self.late is not None:
                        self.late['late_arrival'] = diag
                    self.late_pending = None
                    break
            return
        while self.pending is not None and self.got is None and self.conn.poll(0):
            tag, out = self.conn.recv()
            if tag == 'built':                                        # D2 建控制器的回報（只記錄）
                self.built = out
                continue
            if LATE_RECOVER and tag == 'seg' and out.get('ver', 0) < self.pending['ver']:   # 晚到恢復：前一份遲到結果 ⇒ 只收事件
                self.stale_events += [dict(e_) for e_ in (out.get('events') or [])]
                continue
            self.got = (tag, out, time.perf_counter())

    def tick_boundary(self, q, t_next, n, phi=None, finger=None):
        """在拍邊界 n_k（套用本步輸出之前）呼叫：決定 S_k 是否提交（第一次呼叫時 S_0 已在 start() 準備好），並送下一拍快照。"""
        rec = dict(n=int(n))
        if self.mode in ('nominal', 'recover') and self.pending is not None:
            n_acc = None
            if self.accepted is not None:                             # 已在結果到達時提交（early 模式）
                got, n_acc = self.accepted
                self.accepted = None
            else:
                self.poll()
                got, self.got = self.got, None
            p = self.pending
            if got is not None and got[0] == 'seg' and got[1]['ver'] == p['ver']:
                o = got[1]
                rt_ms = (got[2] - p['w_send']) * 1e3
                rec.update(ver=o['ver'], comm_in_ms=round((o['w_start'] - p['w_send']) * 1e3, 3), compute_ms=round((o['w_done'] - o['w_start']) * 1e3, 2),
                           comm_out_ms=round((got[2] - o['w_done']) * 1e3, 3), roundtrip_ms=round(rt_ms, 2), steps_since_send=int(n - p['n_send']), tail_src=o['tail_src'], tail_mismatch=o['tail_mismatch'])
                rec.update(mode=o.get('mode'), events=o.get('events') or None, sigma=o.get('sigma'), stop_mode=o.get('stop_mode'), parts=o.get('parts'))
                rec.update(stop=o.get('stop'), phase=o.get('phase'), cpu_ms=o.get('cpu_ms'), nivcsw=o.get('nivcsw'))
                self.events += [dict(e, n=int(n)) for e in (o.get('events') or [])]
                if rt_ms <= self.deadline_ms and o['seg'] is not None and o['abort'] is None and o['tail'] is not None:
                    self.seg, self.j = o['seg'], 0
                    self.tail, self.tail_i = o['tail'], 0             # 每次提交都必須附本段的已核停止尾段（沒有就不提交）
                    rec['prop'] = None if o.get('prop') is None else [float(x) for x in o['prop']]
                    self.n_commit += 1
                    rec['commit'] = True
                    rec['commit_step'] = int(n if n_acc is None else n_acc)
                    rec['bind'] = o.get('bind') is not None
                    rec['release'] = bool(o.get('release'))
                    rec['attach'] = bool(o.get('attach'))
                    rec['dr_attach'], rec['dr_release'], rec['q_open'] = bool(o.get('dr_attach')), bool(o.get('dr_release')), o.get('q_open')
                    rec['obj_release'] = bool(o.get('obj_release'))
                    rec['door_bind2'], rec['door_release2'] = bool(o.get('door_bind2')), bool(o.get('door_release2'))
                    if self.stale_events:                             # 晚到恢復：被丟掉的遲到結果裡的事件（段落切換等）隨這次提交送出
                        rec['events'] = list(self.stale_events) + list(rec.get('events') or [])
                        self.events += [dict(e, n=int(n)) for e in self.stale_events]
                        self.stale_events = []
                    if self.mode == 'recover':
                        rec['recovered'] = dict(n_late=self.rec_n, tail_i=self.tail_i)
                        self.n_recovered += 1
                        self.mode, self.rec_n = 'nominal', 0
                    self.last = dict(mode=o.get('mode'), bind=o.get('bind'), done=o.get('done'), stop=o.get('stop'), stop_mode=o.get('stop_mode'), n=int(n))
                else:
                    rec['commit'] = False
                    rec['why'] = 'deadline' if rt_ms > self.deadline_ms else ('abort' if o['abort'] is not None else ('no_tail:' + str(o.get('tail_src')) if o['tail'] is None else 'empty'))
                    rec['ctrl_done'] = bool(o.get('done'))
            else:
                rec['commit'] = False
                rec['why'] = 'not_ready' if got is None else ('error:' + str(got[1])[-1600:] if got[0] == 'error' else 'version_mismatch')
                rec['steps_since_send'] = int(n - p['n_send'])
                rec['wall_since_send_ms'] = round((time.perf_counter() - p['w_send']) * 1e3, 2)
            if not rec['commit'] and rec.get('why') == 'not_ready':
                self.late_pending = dict(p)                          # 結果之後若抵達，記診斷（不提交）
            if not rec['commit'] and LATE_RECOVER and self.tail is not None and (self.last or {}).get('mode') in RECOVER_MODES and rec.get('why') in ('not_ready', 'deadline') and self.rec_n < LATE_MAX_TICKS:
                if self.mode == 'nominal':                            # 晚到恢復：照播已核尾段（同原本），但控制器不作廢；下面送快照附實際播放的尾段
                    self.late = dict(rec)
                self.mode = 'recover'
                self.rec_n += 1
                rec['recover'] = dict(n_late=self.rec_n, tail_i=self.tail_i)
                self.late_log.append(dict(n=int(n), why=rec.get('why'), n_late=self.rec_n, tail_i=self.tail_i))
                self.seg, self.j = None, 0
                self.pending = None
            elif not rec['commit']:                                   # 晚到／錯誤：執行上一段附帶的已核停止尾段；控制器作廢
                self.mode = 'tail' if self.tail is not None else 'no_tail'
                self.late = dict(rec)
                self.seg, self.j = None, 0
                self.pending = None
        if self.mode == 'recover':                                    # 下一拍快照：實際播放的尾段（自本步起）與上一步設定點
            T_ = np.asarray(self.tail, float)
            self.extra = dict(self.extra or {}, resync=dict(rows=T_[self.tail_i:].tolist(), s0=np.asarray(self.last_arm, float).tolist(), i0=int(self.tail_i), n_late=int(self.rec_n)))
        if self.mode in ('nominal', 'recover'):
            self._send(q, t_next, n, phi=phi, finger=finger)
        self.log.append(rec)
        return rec

    def poll_commit(self, n_now):
        """early 模式（預設關）：結果一到、準時（來回 ≤ 期限）、附尾段、無中止 ⇒ 當下即提交（之後拍首必用它，只有執行器工程中止能取消），
        回本拍提案供立刻發布；否則回 None（拍首照原規則判定）。提交判定與拍首判定同一條件。"""
        if not self.early or self.mode != 'nominal' or self.pending is None or self.accepted is not None:
            return None
        self.poll()
        g = self.got
        if g is None or g[0] != 'seg' or g[1]['ver'] != self.pending['ver']:
            return None
        o, rt_ms = g[1], (g[2] - self.pending['w_send']) * 1e3
        if rt_ms <= self.deadline_ms and o['seg'] is not None and o['abort'] is None and o['tail'] is not None:
            self.accepted, self.got = (g, int(n_now)), None
            return None if o.get('prop') is None else np.asarray(o['prop'], float).copy()
        return None

    def output(self):
        """本步要套用的輸出：dict(arm_target, base_twist, finger, ready, ready_ver, stopped) 或 None（尾段已執行完＝停住）。"""
        if self.mode in ('start_rejected', 'prep', 'nack'):
            return None
        if self.mode == 'nominal':
            o = self.seg[self.j]
            self.j += 1
            self.last_arm = np.asarray(o['arm_target'], float).copy()
            return o
        if self.mode in ('tail', 'recover') and self.tail is not None and self.tail_i < len(self.tail):
            r = self.tail[self.tail_i]
            self.tail_i += 1
            self.last_arm = np.asarray(r[:6], float).copy()
            return dict(arm_target=r[:6].copy(), base_twist=r[6:9].copy(), finger=None, ready=False, ready_ver=None, stopped=True, abort=False)
        if self.mode == 'recover' and self.tail is not None and len(self.tail):   # 晚到恢復中尾段已播完：停在最後一列（尾段終點＝停穩）
            r = self.tail[-1]
            self.last_arm = np.asarray(r[:6], float).copy()
            return dict(arm_target=r[:6].copy(), base_twist=np.zeros(3), finger=None, ready=False, ready_ver=None, stopped=True, abort=False)
        return None

    def call(self, name, *args, timeout=2.0):
        self.conn.send(('call', name, args))
        if not self.conn.poll(timeout):
            return ('timeout', None)
        return self.conn.recv()

    def get(self, names, timeout=2.0):
        self.conn.send(('get', list(names)))
        t_end = time.perf_counter() + timeout
        while self.conn.poll(max(t_end - time.perf_counter(), 0.0)):
            tag, out = self.conn.recv()
            if tag == 'get':                                          # 先到的遲到段結果（tick）丟棄
                return out
        return None

    def close(self):
        if getattr(self, '_rx', None) is not None:
            self._rx_stop = True
            self._rx.join(0.2)
        try:
            self.conn.send(None)
        except Exception:                                             # noqa: BLE001
            pass
        self.proc.join(timeout=1.0)
        if self.proc.is_alive():
            self.proc.terminate()
