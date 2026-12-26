#!/usr/bin/env bash
# 把「邊走邊更新」與「里程誤差」裝進正式程式與「雷射修正里程」（全部預設關：D2_PICK_UPD、D2_ODO_ERR、STUB_ODO、D2_LASER_ODO、CSTOP_C、CLEAR_C、HOLD_GI_FIRST、CTRL_GC_IDLE、CTRL_LOG_BG、CTRL_MLOCK 沒設 ⇒ 行為跟原來一樣）。
# 從現在的正式檔產生，全部編譯過才一次原子替換；舊檔備份到 $HOME/.cache/masterthesis_push/upd_backup。Isaac 正在起跑的那幾秒不要執行。
set -e
M=${UPD_M:-/home/howardchen/masterthesis}; G=/home/howardchen/masterthesis/後續研究/里程誤差/邊走邊更新; T=$(mktemp -d); K=${UPD_K:-$HOME/.cache/masterthesis_push/upd_backup}; mkdir -p "$K"
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
$PY "$G/mk.py" "$T" "$M/evaluation/door_pick_ctrl.py"; $PY "$G/mk_isaac.py" "$T/isaac_m8_house_d2.py"; cp "$G/odo_err.py" "$G/stub_isaac_d2.py" "$G/../雷射修正里程/scan_odo.py" "$G/../雷射修正里程/odo_laser.py" "$T/"
CS="$G/../../求解加速/煞停預測_C版"; cp "$CS/cstop_c.c" "$CS/door_cstop_c.py" "$CS/door_cstop.py" "$T/"   # 12/27 煞停預測 C 版（CSTOP_C，預設 0）
$PY "$G/../../求解加速/淨空_C版/mk_clear.py" "$T" "$M/evaluation"; $PY "$G/../../求解加速/底盤輔助求解/mk_hold.py" "$T/gmpc_wb_ramp.py" "$M/evaluation/gmpc_wb_ramp.py"   # 12/27 淨空檢查 C 版（CLEAR_C）、底盤輔助求解先用對偶法（HOLD_GI_FIRST），都預設 0
$PY "$G/../../求解加速/閒空回收/mk_gc.py" "$T/door_ahead_exec.py" "$T/world_d2_node.py"   # 12/27 Python 記憶體回收只在每拍送出後的空檔做（CTRL_GC_IDLE，預設 0）
cp "$G/../../求解加速/等硬碟/ctrl_rt.py" "$T/"; $PY "$G/../../求解加速/等硬碟/mk_rt.py" "$T/door_ahead_exec.py" "$T/world_d2_node.py"   # 12/27 控制拍不等硬碟：紀錄檔交給背景寫、記憶體鎖住（CTRL_LOG_BG、CTRL_MLOCK，預設 0）
$PY - "$T" "$M/evaluation" "$K" <<'P'
import os, shutil, sys
T, E, K = sys.argv[1:4]
W = {'b_d2_node.py': 'motm_b/b_d2_node.py', 'world_d2_node.py': 'motm_dry/world_d2_node.py', 'stub_isaac_d2.py': 'motm_dry/stub_isaac_d2.py', 'door_ahead_exec.py': 'door_ahead_exec.py',
     'door_pick_ctrl.py': 'door_pick_ctrl.py', 'door_drawer_ctrl.py': 'door_drawer_ctrl.py', 'isaac_m8_house_d2.py': 'isaac_m8_house_d2.py', 'odo_err.py': 'odo_err.py',
     'scan_odo.py': 'scan_odo.py', 'odo_laser.py': 'odo_laser.py', 'door_cstop.py': 'door_cstop.py', 'door_cstop_c.py': 'door_cstop_c.py', 'cstop_c.c': 'cstop_c.c',
     'door_clear_door_fast.py': 'door_clear_door_fast.py', 'rear_bin.py': 'rear_bin.py', 'door_exit_ctrl.py': 'door_exit_ctrl.py', 'door_pass_ctrl.py': 'door_pass_ctrl.py', 'door_clear_c.py': 'door_clear_c.py', 'clear_c.c': 'clear_c.c', 'gmpc_wb_ramp.py': 'gmpc_wb_ramp.py', 'ctrl_rt.py': 'ctrl_rt.py'}
for a in W:
    if a.endswith('.py'): compile(open(os.path.join(T, a), encoding='utf-8').read(), a, 'exec')
for a, b in W.items():
    d = os.path.join(E, b)
    if os.path.exists(d): shutil.copy2(d, os.path.join(K, a))
    shutil.copyfile(os.path.join(T, a), d + '.new')
    if os.path.exists(d): shutil.copymode(d, d + '.new')
for b in W.values(): os.replace(os.path.join(E, b) + '.new', os.path.join(E, b))
print('已裝', len(W), '個檔案；備份在', K)
P
if [ "$M" = /home/howardchen/masterthesis ]; then cd "$M"; F=(evaluation/scan_odo.py evaluation/odo_laser.py evaluation/door_cstop.py evaluation/door_cstop_c.py evaluation/cstop_c.c evaluation/door_clear_c.py evaluation/clear_c.c evaluation/door_clear_door_fast.py evaluation/rear_bin.py evaluation/door_exit_ctrl.py evaluation/door_pass_ctrl.py evaluation/gmpc_wb_ramp.py evaluation/ctrl_rt.py); git add "${F[@]}" && git commit -q -m "光達修正里程、煞停預測與淨空 C 版、底盤輔助求解裝進正式程式（預設關）" -- "${F[@]}" || true; fi
