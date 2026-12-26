#!/usr/bin/env bash
# 把「邊走邊更新」與「里程誤差」裝進正式程式與「雷射修正里程」（全部預設關：D2_PICK_UPD、D2_ODO_ERR、STUB_ODO、D2_LASER_ODO、CSTOP_C 沒設 ⇒ 行為跟原來一樣）。
# 從現在的正式檔產生，全部編譯過才一次原子替換；舊檔備份到 $HOME/.cache/masterthesis_push/upd_backup。Isaac 正在起跑的那幾秒不要執行。
set -e
M=${UPD_M:-/home/howardchen/masterthesis}; G=/home/howardchen/masterthesis/後續研究/里程誤差/邊走邊更新; T=$(mktemp -d); K=${UPD_K:-$HOME/.cache/masterthesis_push/upd_backup}; mkdir -p "$K"
PY="env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3"
$PY "$G/mk.py" "$T" "$M/evaluation/door_pick_ctrl.py"; $PY "$G/mk_isaac.py" "$T/isaac_m8_house_d2.py"; cp "$G/odo_err.py" "$G/stub_isaac_d2.py" "$G/../雷射修正里程/scan_odo.py" "$G/../雷射修正里程/odo_laser.py" "$T/"
CS="$G/../../求解加速/煞停預測_C版"; cp "$CS/cstop_c.c" "$CS/door_cstop_c.py" "$CS/door_cstop.py" "$T/"   # 12/27 煞停預測 C 版（CSTOP_C，預設 0）
$PY - "$T" "$M/evaluation" "$K" <<'P'
import os, shutil, sys
T, E, K = sys.argv[1:4]
W = {'b_d2_node.py': 'motm_b/b_d2_node.py', 'world_d2_node.py': 'motm_dry/world_d2_node.py', 'stub_isaac_d2.py': 'motm_dry/stub_isaac_d2.py', 'door_ahead_exec.py': 'door_ahead_exec.py',
     'door_pick_ctrl.py': 'door_pick_ctrl.py', 'door_drawer_ctrl.py': 'door_drawer_ctrl.py', 'isaac_m8_house_d2.py': 'isaac_m8_house_d2.py', 'odo_err.py': 'odo_err.py',
     'scan_odo.py': 'scan_odo.py', 'odo_laser.py': 'odo_laser.py', 'door_cstop.py': 'door_cstop.py', 'door_cstop_c.py': 'door_cstop_c.py', 'cstop_c.c': 'cstop_c.c'}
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
if [ "$M" = /home/howardchen/masterthesis ]; then cd "$M"; F=(evaluation/scan_odo.py evaluation/odo_laser.py evaluation/door_cstop.py evaluation/door_cstop_c.py evaluation/cstop_c.c); git add "${F[@]}" && git commit -q -m "雷射修正里程、煞停預測 C 版裝進正式程式（預設關）" -- "${F[@]}" || true; fi
