"""12/15 後續研究 B：情境自適應的天花板檢查（決定要不要訓練 RL）。

問題：「最好的權重會不會隨情境改變？」若各情境事後挑最佳權重（oracle）比單一最佳固定權重 F 好得不明顯（< 重複趟波動），
RL（看情境換權重）就沒有空間。
做法：8 個情境 × 9 組權重（原權重 O、最佳固定 F、F 單軸往上／往下 7 組），O／F 各 2 趟、其餘 1 趟；
倍率語意同 search_fixed_1（舊包裝：取物段＝名目²），才能跟 F 的搜尋結果直接比。
J 同搜尋（時間比＋0.3 平順比＋0.2 閉爪誤差比＋安全／即時罰；失敗＝3），基準＝該情境 O 成功趟平均。
用法：python3 scenario_panel.py <輸出資料夾> [--task table|door|place] [--dry] [--analyze]
可中斷後同指令接續（已有結果的趟直接讀）。"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import search_fixed as SF                                             # noqa: E402

F = dict(kq=0.3934, kb=1.6847, ka=5.0, kw=3.1434)                     # search_fixed_1 最佳 J（新情境驗證 J 1.321）
LO, HI = 0.2, 5.0


def _f(**k):
    m = dict(F)
    for kk, fac in k.items():
        m[kk] = round(min(HI, max(LO, F[kk] * fac)), 4)
    return m


PANEL = dict(O=dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0), F=dict(F),
             qU=_f(kq=2.5), qD=_f(kq=0.5), bU=_f(kb=2.0), bD=_f(kb=0.5), wU=_f(kw=1.6), wD=_f(kw=0.5), aD=_f(ka=0.5),
             aQ=_f(ka=0.25))                                          # 12/16 放置位置檢查用：ka 再減半（1.25）
# 行人時間偏移：用 vfx_b_* 軌跡離線掃 D2_WALKER_T0（行人速度比例 0.75）挑出「夾取時擦身 0.25–0.27 m」「接近途中路線交叉」
SCEN = dict(
    q=dict(zh='安靜（無行人）', env=dict(CYL_SEED=5, D2_WALKERS=0)),
    p1=dict(zh='夾取時行人擦身 A', env=dict(CYL_SEED=5, D2_WALKER_T0=39)),
    p2=dict(zh='夾取時行人擦身 B', env=dict(CYL_SEED=2, D2_WALKER_T0=39)),
    d1=dict(zh='接近途中行人橫越 A', env=dict(CYL_SEED=5, D2_WALKER_T0=88)),
    d2=dict(zh='接近途中行人橫越 B', env=dict(CYL_SEED=2, D2_WALKER_T0=87)),
    f=dict(zh='行人快一倍', env=dict(CYL_SEED=4, D2_WALKER_T0=50, D2_WALKER_SPEED_SCALE=1.5)),
    # 12/16 更正：e（東側）拿掉——茶几段只從西側接近，東側圓柱離車約 1 m 搆不到，每趟空等到 900 s 時限；
    # 原 c 的 CYL_XY 用了場景座標（替身要世界座標＝場景＋(0.8497, 1.8998)），圓柱不在茶几上 ⇒ 改 c2：世界 (2.15, 4.20)，離西緣 0.25 m（西側帶 0.05–0.18）。
    c2=dict(zh='圓柱較深（離西緣 0.25 m）', env=dict(CYL_SEED=6, CYL_XY='2.15,4.20', D2_WALKER_T0=62)),
)
CF = dict(lam_s=0.3, lam_e=0.2, fail=3.0, d_safe=0.30, pen_safe=0.5, pen_rt=0.2)
# 開門段（Howard 12/15「不同任務權重也不同吧」）：原起點（門前）→ 放開門把後第一個穿門階段事件（pass_phase；END_AT 只比對控制器事件，release_committed 是世界端事件、比不到）；門把手接近＋抓持＋開門 85°。
# 沒有閉爪誤差項（e 恆為 1）；把手觀測雜訊（D2_OBS_NOISE_*）只在這段有作用。
DOOR_SCEN = dict(
    n=dict(zh='開門 名目', env=dict()),
    v=dict(zh='開門 把手觀測雜訊×4', env=dict(D2_OBS_NOISE_MM=4.0, D2_OBS_NOISE_DEG=0.8)),
    w=dict(zh='開門 行人偏移 20 s', env=dict(D2_WALKER_T0=20)),
)
# 放置位置（Howard 12/16「圓柱不一定放在茶几，放其他地方怎麼辦」）：茶几段同一起點（穿門後客廳），圓柱改放客廳其他家具（CYL_FURN，替身＋監督可達性地圖同一份），
# 先驗目標 B_PICK_PRIOR＝離可接近側檯面邊 0.6 m、面向家具（同茶几 1.3,4.2,0）。離線可達性（placement/reach_*.json）：0.45–0.6 m 可、0.75 m 只剩邊緣、0.9 m 以上搆不到。
# 無行人（只看位置效應）；權重 O、F、aD（ka 2.5）、aQ（ka 1.25）——開門段只有把 ka 降下來才抓得到門把。
PLACE_SCEN = dict(
    ct=dict(zh='茶几 0.45 m 西側（客廳中央）', env=dict(CYL_SEED=5, CYL_SIDE='west', D2_WALKERS=0)),
    ea=dict(zh='邊桌 A 0.5 m 西側（客廳東南、近門）', env=dict(CYL_FURN='end_table_a', CYL_SIDE='west', CYL_SEED=1, B_PICK_PRIOR='3.75,1.4,0.0', D2_WALKERS=0)),
    eb=dict(zh='邊桌 B 0.5 m 西側（客廳東北）', env=dict(CYL_FURN='end_table_b', CYL_SIDE='west', CYL_SEED=1, B_PICK_PRIOR='3.75,7.2,0.0', D2_WALKERS=0)),
    tv=dict(zh='電視櫃 0.5 m 東側（客廳西牆）', env=dict(CYL_FURN='tv_stand', CYL_SIDE='east', CYL_SEED=1, B_PICK_PRIOR='-3.87,4.0,3.1416', D2_WALKERS=0)),
    mc=dict(zh='邊櫃 0.6 m 東側（客廳西北）', env=dict(CYL_FURN='media_cabinet', CYL_SIDE='east', CYL_SEED=1, B_PICK_PRIOR='-3.87,6.6,3.1416', D2_WALKERS=0)),
    # 12/16 tv 原權重 pick_unreachable：移動中夾取選位要求往下一站（抽屜）方向經過，靠西牆的電視櫃沒有這種夾取線；不限方向就選得到 ⇒ 開 PICK_FLOW_FREE_DIR 重跑
    tv2=dict(zh='電視櫃 0.5 m 東側（不限經過方向）', env=dict(CYL_FURN='tv_stand', CYL_SIDE='east', CYL_SEED=1, B_PICK_PRIOR='-3.87,4.0,3.1416', D2_WALKERS=0, PICK_FLOW_FREE_DIR=1)),
    mc2=dict(zh='邊櫃 0.6 m 東側（不限經過方向）', env=dict(CYL_FURN='media_cabinet', CYL_SIDE='east', CYL_SEED=1, B_PICK_PRIOR='-3.87,6.6,3.1416', D2_WALKERS=0, PICK_FLOW_FREE_DIR=1)),
)
# 速度上限檢查（Howard 12/16「可能是車速限制導致的」）：各權重組合每段時間差 ≤0.1 s ⇒ 時間由速度上限＋排定時程決定、權重只改平順。
# 權重固定 F，把軟體速度上限（都不是硬體極限；導航 0.26＝輪速 95% 不動）一起放大 1.5／2 倍：抓取點／抓取線速度（PICK_FLOW_V_CYL、PICK_LINE_V_CYL 0.10）、
# 放盒／收臂關節峰速（D2_BIN_QD 0.8、PASS_STOW_QD 0.6 rad/s）、放盒收臂中底盤限速（D2_BIN_V 0.15）。基準＝F（J 以 F 成功趟為 1.5）。
SPEED_ENV = dict(s15=dict(PICK_FLOW_V_CYL=0.15, PICK_LINE_V_CYL=0.15, D2_BIN_QD=1.2, PASS_STOW_QD=0.9, D2_BIN_V=0.22),
                 s20=dict(PICK_FLOW_V_CYL=0.20, PICK_LINE_V_CYL=0.20, D2_BIN_QD=1.6, PASS_STOW_QD=1.2, D2_BIN_V=0.26),
                 # Howard 12/16「速度開放到輪級限制」：底盤各軟體上限＝輪級推導單軸上限 0.2775 m/s（硬體分析表；斜向 0.392 由輪級 λ 限制管）、
                 # 手臂關節峰速 3.0 rad/s（Lite 6 手冊 180°/s＝3.14）；求解器本身的關節速度界、輪級 λ、CBF／Shield／淨空都不動。
                 shw=dict(PICK_FLOW_V_CYL=0.2775, PICK_LINE_V_CYL=0.2775, PICK_FLOW_V_HI=0.2775, PICK_MERGE_V_HI=0.2775, D2_BIN_V=0.2775, PASS_STOW_V=0.2775,
                          D2_BIN_QD=3.0, PASS_STOW_QD=3.0),
                 # 12/16 永遠最快（RL 要贏的基準；＝RL_SPEED 動作 0）：抓取點＝選位找得到的最高檔（PICK_V_AUTO）、放盒／收臂開到硬體上限
                 vmax=dict(PICK_V_AUTO=1, D2_BIN_V=0.2775, D2_BIN_QD=3.0, PASS_STOW_QD=3.0, PASS_STOW_V=0.2775))
PANEL.update({k: dict(F, _env=v) for k, v in SPEED_ENV.items()})
SPEED_SCEN = dict(ct=PLACE_SCEN['ct'], ea=PLACE_SCEN['ea'], eb=PLACE_SCEN['eb'], p1=SCEN['p1'])
SPEED_SCEN_NW = dict(ct=PLACE_SCEN['ct'], ea=PLACE_SCEN['ea'], eb=PLACE_SCEN['eb'])   # 12/17 分階段速度檢查：三個無行人位置
# 12/17 RL 最終比較（rl_3 訓練完）：F／vmax／RL（決定式、最終策略），5 情境 × 3 趟；eaw＝邊桌 A＋行人偏移 75（訓練中 3 次碰撞／淨空中止的時段）
_EA = dict(PLACE_SCEN['ea']['env']); _EA.pop('D2_WALKERS', None)
FINAL_SCEN = dict(ct=PLACE_SCEN['ct'], p1=SCEN['p1'], ea=PLACE_SCEN['ea'], eb=PLACE_SCEN['eb'],
                  eaw=dict(zh='邊桌 A＋行人偏移 75', env=dict(_EA, D2_WALKER_T0=75)),
                  ctw=dict(zh='茶几種子 7＋行人偏移 35.1（訓練第 177 趟碰撞）', env=dict(CYL_SEED=7, CYL_SIDE='west', D2_WALKER_T0=35.1)))
_RL3 = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重', 'rl_3')
def _rl_env():
    import json as _j
    cf_ = _j.load(open(os.path.join(_RL3, 'config.json')))
    return dict(cf_.get('extra_env') or {}, RL_BASE=cf_['base'], RL_POLICY=os.path.join(_RL3, 'policy_final.npz'), RL_DET='1', RL_EVERY=str(cf_.get('rl_every', 10)),
                RL_LOG=os.path.join(_RL3, 'final_logs', 'final'), B_W_ONCE='1')
PANEL['rl'] = dict(_only_env=True)                                    # env 在 env_of 時才讀（rl_3 config／最終策略檔）
# 12/17 分階段速度檢查（F 權重固定）：抓取 G／放盒 B／收臂 S 各 ×1 或 ×1.5 的 2³ 組合。抓取 ×1.5＝選位在 0.10／0.12／0.15 找得到的最高檔（幾何不可行就自動留 0.10）；
#   放盒＝D2_BIN_V 0.15→0.225、D2_BIN_QD 0.8→1.2；收臂（放盒後 BIN_STOW）＝D2_BIN_STOW_V／D2_BIN_STOW_QD（door_pick_ctrl 12/17 新開關），不加速時明寫回 F 值。
def _phase_env(g, b, s_):
    e = {}
    if g:
        e.update(PICK_V_AUTO=1, PICK_V_AUTO_LIST='0.10,0.12,0.15')
    if b:
        e.update(D2_BIN_V=0.225, D2_BIN_QD=1.2)
    e.update(D2_BIN_STOW_V=0.225 if s_ else 0.15, D2_BIN_STOW_QD=1.2 if s_ else 0.8)
    return e
PHASE_SET = dict(P1=(1, 0, 0), P2=(0, 1, 0), P3=(0, 0, 1), P4=(1, 1, 0), P5=(1, 0, 1), P6=(0, 1, 1), P7=(1, 1, 1))
PANEL.update({k: dict(F, _env=_phase_env(*v)) for k, v in PHASE_SET.items()})
# 12/18 收臂上限：放盒固定 ×1.5（P6），收臂關節速度 ×2／×2.5／×3（1.6／2.0／2.4 rad/s，Lite 6 上限 3.0），收臂底盤框同 ×1.5（0.225）
for _k, _qd in (('S20', 1.6), ('S25', 2.0), ('S30', 2.4)):
    PANEL[_k] = dict(F, _env=dict(D2_BIN_V=0.225, D2_BIN_QD=1.2, D2_BIN_STOW_V=0.225, D2_BIN_STOW_QD=_qd))
# 12/18 rl_4 最終比較：RL4-zero（新版選位、動作 0）與 RL4（凍結策略 v99，確定性）；F／P6 沿用 phase_1 紀錄
_R4D = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究', 'B_學習式權重', 'rl_4')
_R4E = dict(RL4=1, RL4_DET=1, PICK_V_AUTO=1, PICK_V_AUTO_LIST='0.10,0.12,0.15', RL4_RANGE='grasp=0.75,1.5;bin=0.75,1.5;stow=0.75,2.0')
PANEL['z'] = dict(F, _env=dict(_R4E, RL4_POLICY=os.path.join(_R4D, 'no_policy.npz'), RL4_LOG=os.path.join(_R4D, 'final_logs', 'z')))
PANEL['r4'] = dict(F, _env=dict(_R4E, RL4_POLICY=os.path.join(_R4D, 'policy_final_v99.npz'), RL4_LOG=os.path.join(_R4D, 'final_logs', 'r4')))
# 12/18 第二份審查：拿掉抓取決策（v99 只決定放盒／收臂）。g0＝原 F 選位（PICK_V_AUTO 關）＋原速；g1＝新版選位（PICK_V_AUTO）＋抓取固定 F 速度 ⇒ 分開選位與抓取速度
_R4G = {k: v for k, v in _R4E.items() if k not in ('PICK_V_AUTO', 'PICK_V_AUTO_LIST')}
PANEL['g0'] = dict(F, _env=dict(_R4G, RL4_GRASP='off', RL4_POLICY=os.path.join(_R4D, 'policy_final_v99.npz'), RL4_LOG=os.path.join(_R4D, 'final_logs', 'g0')))
PANEL['g1'] = dict(F, _env=dict(_R4E, RL4_GRASP='f', RL4_POLICY=os.path.join(_R4D, 'policy_final_v99.npz'), RL4_LOG=os.path.join(_R4D, 'final_logs', 'g1')))
# 12/18 rl_4 第二階段（行人情境訓練）：凍結 rl_4s2 最終策略，抓取同 g0（原選位原速），RL 只決定放盒／收臂。
# 行人情境：p1／eaw 在訓練分布內（ct、ea 位置＋t0 35–80），ctw 換圓柱種子 7（訓練沒有），ebw 是沒訓練的位置（t0 60 由無行人軌跡離線估計：出發／抓取 >1.8 m、放盒 0.73、收臂 0.68 m）
# 12/18 19:30 改用 rl_4s2b（狀態只看行人、預測 8 s；rl_4s2 狀態看不到行人已停）
_R4S2 = os.path.join(os.path.dirname(_R4D), 'rl_4s2b')
PANEL['s2'] = dict(F, _env=dict(_R4G, RL4_GRASP='off', RL4_OBS='walker', RL4_OBS_H=8, RL4_POLICY=os.path.join(_R4S2, 'policy_final.npz'), RL4_LOG=os.path.join(_R4S2, 'final_logs', 's2')))
# 12/18 22:30 手寫規則對照 h2（同 RL4_OBS=walker 特徵，不用策略）：放盒 行人預測最近 <1.0 m ⇒ ×1.15 否則 ×1.5；收臂 <0.5 m ⇒ ×0.9 否則 ×1.8。
# 門檻與倍率取自 rl_4s2b 第 24–49 趟的行為（等於把 RL 學到的規律寫死），用來回答「簡單規則能不能做到一樣好」。
PANEL['h2'] = dict(F, _env=dict(_R4G, RL4_GRASP='off', RL4_OBS='walker', RL4_OBS_H=8, RL4_RULE='bin=1.0,1.15,1.5;stow=0.5,0.9,1.8',
                                RL4_POLICY=os.path.join(_R4S2, 'no_policy.npz'), RL4_LOG=os.path.join(_R4S2, 'final_logs', 'h2')))
W_SCEN = dict(p1=FINAL_SCEN['p1'], ctw=FINAL_SCEN['ctw'], eaw=FINAL_SCEN['eaw'],
              ebw=dict(zh='邊桌 B＋行人偏移 60（未訓練位置）', env=dict({k: v for k, v in PLACE_SCEN['eb']['env'].items() if k != 'D2_WALKERS'}, D2_WALKER_T0=60)))
# 12/18 開門段分階段速度（原權重 O；F 在開門段 0/6）：放開門把後收臂 PASS_STOW_V／QD 0.15／0.6 → ×1.5；穿門 PASS_DOOR_V／PASS_NEAR_V 0.15／0.12 → ×1.5。收尾點 pick_phase（取物控制器第一個事件：含放手、收臂、穿門、開到茶几；本流程沒有 pass_done）
_O = dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0)
PANEL['DS'] = dict(_O, _env=dict(PASS_STOW_V=0.225, PASS_STOW_QD=0.9))
PANEL['DP'] = dict(_O, _env=dict(PASS_DOOR_V=0.225, PASS_NEAR_V=0.18))
PANEL['DSP'] = dict(_O, _env=dict(PASS_STOW_V=0.225, PASS_STOW_QD=0.9, PASS_DOOR_V=0.225, PASS_NEAR_V=0.18))
# 12/19 速度 × 權重（外部建議：加速後最佳 W-GMPC 權重會不會變；能不能用權重壓下加速增加的抖動、保住省下的時間）
#   速度＝放盒＋收臂同倍率 ×1.0／1.25／1.5／1.75（底盤 0.15×、關節 0.8×；×1.75＝0.2625 m/s 仍在單軸輪級 0.2775 內）
#   權重（相對 F）：Sm 偏重平順（kb ×2、ka ×1.5）、qU 偏重追蹤（kq ×2.5）、aU 偏重手臂平順（ka ×2）；倍率包裝夾在 [0.1, 10]，不用 _f 的 [0.2, 5] 搜尋範圍
#   F 權重 ×1.0＝F、×1.5＝P6 沿用 spx1 同標籤紀錄
def _spd(m):
    return dict(D2_BIN_V=round(0.15 * m, 4), D2_BIN_QD=round(0.8 * m, 4), D2_BIN_STOW_V=round(0.15 * m, 4), D2_BIN_STOW_QD=round(0.8 * m, 4))
WS_W = dict(F=dict(F), Sm=dict(F, kb=round(F['kb'] * 2, 4), ka=round(F['ka'] * 1.5, 4)), qU=dict(F, kq=round(F['kq'] * 2.5, 4)), aU=dict(F, ka=round(F['ka'] * 2, 4)))
WS_V = {'10': 1.0, '125': 1.25, '15': 1.5, '175': 1.75}
WS_KEYS = []
for _w, _wm in WS_W.items():
    for _v, _m in WS_V.items():
        _k = {('F', '10'): 'F', ('F', '15'): 'P6'}.get((_w, _v), 'w%s_v%s' % (_w, _v))
        if _k not in ('F', 'P6'):
            PANEL[_k] = dict(_wm, _env=_spd(_m))
        WS_KEYS.append(_k)
# 12/19 ka 再搜尋（速度×權重發現 F 的 ka 卡在舊搜尋上限 5、ka 10 又碰到包裝夾限）：放盒＋收臂固定 ×1.5，其餘權重同 F，ka＝5（P6 沿用）／7.5／10（waU_v15 沿用）／12.5／15／20；
#   B_W_HI＝25 放寬包裝上限（weights.py，預設 10）。看平順、閉爪誤差（抓取精度）、成功率；邊桌 B（rl_4 未訓練位置）一起測，避免 ka 只對兩個位置合適
KA_KEYS = []
for _ka in (5.0, 7.5, 10.0, 12.5, 15.0, 20.0):
    _k = {5.0: 'P6', 10.0: 'waU_v15'}.get(_ka, 'wka%s_v15' % str(_ka).replace('.', 'p'))
    if _k not in PANEL:
        PANEL[_k] = dict(F, ka=_ka, _env=dict(_spd(1.5), B_W_HI=25))
    KA_KEYS.append(_k)
TASK = dict(table=dict(scen=SCEN, prefix='sp1', script='run_seg.sh', base_env={}),
            door=dict(scen=DOOR_SCEN, prefix='spd1', script='run_stub.sh', base_env=dict(D2_END_AT='pass_phase')),
            place=dict(scen=PLACE_SCEN, prefix='spp1', script='run_seg.sh', base_env={}, panel=('O', 'F', 'aD', 'aQ')),
            speed=dict(scen=SPEED_SCEN, prefix='sps1', script='run_seg.sh', base_env={}, panel=('F', 's15', 's20', 'shw', 'vmax'), ref='F', rep2=('vmax',)),
            final=dict(scen=FINAL_SCEN, prefix='spf1', script='run_seg.sh', base_env={}, panel=('F', 'vmax', 'rl'), ref='F', reps=3),
            phase=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F', 'P1', 'P2', 'P3', 'P4', 'P5', 'P6', 'P7'), ref='F', reps=3),
            stowmax=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'S20', 'S25', 'S30'), ref='F', reps=3),
            rl4final=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'z', 'r4'), ref='F', reps=3),
            rl4final2=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'z', 'r4', 'g0', 'g1'), ref='F', reps=3),
            rl4s2w=dict(scen=W_SCEN, prefix='spf1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'g0', 's2', 'h2'), ref='F', reps=3),   # F 沿用 rl_3 最終比較（spf1 同標籤）
            rl4s2n=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'g0', 's2', 'h2'), ref='F', reps=3),
            wspeed=dict(scen=dict(ct=PLACE_SCEN['ct'], ea=PLACE_SCEN['ea']), prefix='spx1', script='run_seg.sh', base_env={}, panel=tuple(WS_KEYS), ref='F', reps=3),   # 12/19 速度 × 權重
            karm=dict(scen=SPEED_SCEN_NW, prefix='spx1', script='run_seg.sh', base_env={}, panel=('F',) + tuple(KA_KEYS), ref='F', reps=3),   # 12/19 ka 再搜尋（×1.5）
            kaw=dict(scen=dict(p1=W_SCEN['p1'], ctw=W_SCEN['ctw'], eaw=W_SCEN['eaw']), prefix='spf1', script='run_seg.sh', base_env={}, panel=('F', 'P6', 'wka12p5_v15', 'wka20p0_v15'), ref='F', reps=3),   # 12/19 新 ka 行人驗證（F／P6 沿用 rl4s2w；邊桌 B＋行人各組都死在抓取段不列）  # F／P6／g0 沿用，只跑 s2
            doorspeed=dict(scen=dict(n=DOOR_SCEN['n'], w=DOOR_SCEN['w']), prefix='spds2', script='run_stub.sh', base_env=dict(D2_END_AT='pick_phase'), panel=('O', 'DS', 'DP', 'DSP'), ref='O', reps=3))   # F／P6 沿用 phase_1 紀錄（同標籤）
_TK = sys.argv[sys.argv.index('--task') + 1] if '--task' in sys.argv else 'table'
T = TASK[_TK]
SCEN = T['scen']
if T.get('panel'):
    PANEL = {k: PANEL[k] for k in T['panel']}
else:
    PANEL = {k: v for k, v in PANEL.items() if '_env' not in v and '_only_env' not in v}
REF = T.get('ref', 'O')                                               # J 的基準組（該情境成功趟平均）；速度檢查用 F
BASE2 = tuple(dict.fromkeys((REF, 'F')))                              # 先跑、最後重複的組


WALL_MAX = 600                                                        # 一趟牆鐘上限（茶几段正常 3–4.5 分、Nav2 看門狗重跑再加 2.5 分）；超過 ⇒ 收掉、記 wall_timeout


def _busy():
    import subprocess
    return subprocess.run(['pgrep', '-f', '[r]un_d2_stub.sh|[w]orld_d2_node|[s]tub_isaac_d2'], stdout=subprocess.DEVNULL).returncode == 0


def _kill_all(tag):
    """收掉這一趟（含看門狗、收尾守護，避免看門狗在收掉後又以 <TAG>r 重跑）。"""
    import subprocess
    if tag:
        subprocess.run(['pkill', '-f', '[n]av_watchdog.sh %s' % tag]); subprocess.run(['pkill', '-f', '[s]tub_end_guard.sh %s' % tag])
    subprocess.run(['bash', os.path.join(SF.ROOT, 'mission', 'tools', 'kill_all.sh')], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(5)


def run_one(tag, env):
    """一趟（茶几段 run_seg.sh／開門段 run_stub.sh）。12/16 更正：原 search_fixed.run_seg 等不到結果就放棄、前一趟還在跑 ⇒
    下一趟被 wait_clean 擋下沒起跑（sp1 第一輪 q／p1 的失敗都是這樣）。改成：起跑前等乾淨（10 分鐘不乾淨就收掉）、
    牆鐘上限 WALL_MAX 到就收掉記 wall_timeout、收尾後確認替身程序結束。"""
    import subprocess
    D = SF.D
    timed_out = False
    if not os.path.exists(os.path.join(D, tag + '_stub.json')) and not os.path.exists(os.path.join(D, tag + 'r_stub.json')):
        t_ = time.time()
        while _busy() and time.time() - t_ < 600:
            time.sleep(10)
        if _busy():
            _kill_all('')
        for _ in range(60):
            try:
                if int(open('/sys/class/hwmon/hwmon2/temp1_input').read()) <= 75000:
                    break
            except Exception:                                         # noqa: BLE001
                break
            time.sleep(10)
        subprocess.run(['bash', os.path.join(SF.ROOT, 'mission', 'launch', T['script']), tag] + ['%s=%s' % kv for kv in env.items()], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        t0 = time.time()
        while not (os.path.exists(os.path.join(D, tag + '_stub.json')) or os.path.exists(os.path.join(D, tag + 'r_stub.json'))):
            if time.time() - t0 > WALL_MAX:
                timed_out = True
                break
            time.sleep(5)
        if timed_out:
            _kill_all(tag)
        else:
            time.sleep(15)
            for _ in range(40):
                if not _busy():
                    break
                time.sleep(3)
            if _busy():
                _kill_all(tag)
    if not os.path.exists(os.path.join(D, tag + '_stub.json')) and os.path.exists(os.path.join(D, tag + 'r_stub.json')):
        tag = tag + 'r'                                               # 12/19 更正：沿用舊紀錄時也要認重試趟（原本只在新跑那一支，karm 沿用 ea_waU_v15_r3 時評分找不到檔）
    try:
        r = SF.seg_score.score(tag)
    except Exception as e:                                            # noqa: BLE001
        r = dict(tag=tag, ok=False, why=['score_error:' + repr(e)[:200]])
    if timed_out:
        r = dict(r, ok=False, why=['wall_timeout'] + list(r.get('why') or []))
    return r


def plan():
    """先 O、F 第 1 趟（各情境都有基準就能先看）→ 單軸 7 組 → O、F 第 2 趟。"""
    if T.get('reps'):                                                 # 12/17 最終比較：每組每情境 reps 趟，輪流跑（第 r 輪各組各情境一趟）
        return [(s, k, r) for r in range(1, int(T['reps']) + 1) for s in SCEN for k in PANEL]
    P = []
    for s in SCEN:
        for k in BASE2:
            P.append((s, k, 1))
    for k in PANEL:
        if k in BASE2:
            continue
        for s in SCEN:
            P.append((s, k, 1))
    for s in SCEN:
        for k in BASE2 + tuple(T.get('rep2', ())):                  # rep2：另外補第 2 趟的組（12/16 vmax）
            P.append((s, k, 2))
    return P


def tag_of(s, k, r):
    return '%s_%s_%s_r%d' % (T['prefix'], s, k, r)


def env_of(s, k):
    e = {kk: str(v) for kk, v in dict(T['base_env'], **SCEN[s]['env']).items()}
    if PANEL[k].get('_only_env'):                                     # RL：權重由策略給，不設 B_W
        e.update({kk: str(v) for kk, v in _rl_env().items()})
        return e
    e.update(SF.env_of({kk: v for kk, v in PANEL[k].items() if kk != '_env'}))
    e.update({kk: str(v) for kk, v in (PANEL[k].get('_env') or {}).items()})   # 速度檢查：權重以外的設定
    return e


def analyze(out):
    rows = [json.loads(l) for l in open(os.path.join(out, 'runs.jsonl'))] if os.path.exists(os.path.join(out, 'runs.jsonl')) else []
    by = {}
    for r in rows:
        by.setdefault((r['s'], r['k']), []).append(r['res'])
    res = dict(scen={}, panel=PANEL)
    allJ = {k: [] for k in PANEL}
    for s in SCEN:
        oks = [x for x in by.get((s, REF), []) if x.get('ok') and x.get('T_seg') is not None]
        if not oks:
            res['scen'][s] = dict(zh=SCEN[s]['zh'], note='O 沒有成功趟，無基準'); continue
        ref = dict(T_seg=np.mean([x['T_seg'] for x in oks]), jerk_base_rms=np.mean([x['jerk_base_rms'] for x in oks]),
                   jerk_arm_rms=np.mean([x['jerk_arm_rms'] for x in oks]), close_ep_mm=np.mean([x['close_ep_mm'] for x in oks if x.get('close_ep_mm')] or [1.0]))
        S = dict(zh=SCEN[s]['zh'], ref=dict((a, round(float(b), 4)) for a, b in ref.items()), sets={})
        for k in PANEL:
            xs = by.get((s, k), [])
            if not xs:
                continue
            Js, parts = [], []
            for x in xs:
                J, p = SF.cost([x], [ref], CF)
                Js.append(J); parts.append(p[0])
            S['sets'][k] = dict(J=round(float(np.mean(Js)), 4), Js=[round(j, 4) for j in Js], n=len(Js), n_fail=sum(1 for p in parts if p.get('fail')),
                                t=[p.get('t') for p in parts], s=[p.get('s') for p in parts], e=[p.get('e') for p in parts],
                                dmin=[x.get('walker_dmin') for x in xs], T=[x.get('T_seg') for x in xs], why=[x.get('why') for x in xs if not x.get('ok')])
            allJ[k].append((s, float(np.mean(Js))))
        if 'F' in S['sets']:
            best = min(S['sets'], key=lambda k: S['sets'][k]['J'])
            S['best'] = best
            S['gain_vs_F'] = round(S['sets']['F']['J'] - S['sets'][best]['J'], 4)
            fj = S['sets']['F']['Js']
            S['F_rep_diff'] = round(abs(fj[0] - fj[1]), 4) if len(fj) == 2 else None
        res['scen'][s] = S
    done = [s for s in res['scen'] if 'gain_vs_F' in res['scen'][s] and len(res['scen'][s]['sets']) == len(PANEL)]
    if done:
        oracle = float(np.mean([res['scen'][s]['sets'][res['scen'][s]['best']]['J'] for s in done]))
        glob = {k: float(np.mean([res['scen'][s]['sets'][k]['J'] for s in done])) for k in PANEL}
        gbest = min(glob, key=glob.get)
        F_rep = [res['scen'][s]['F_rep_diff'] for s in done if res['scen'][s].get('F_rep_diff') is not None]
        res['summary'] = dict(n_scen=len(done), oracle_mean=round(oracle, 4), fixed_mean={k: round(v, 4) for k, v in glob.items()},
                              best_single=gbest, ceiling_vs_F=round(glob['F'] - oracle, 4), ceiling_vs_best_single=round(glob[gbest] - oracle, 4),
                              F_rep_absdiff_mean=round(float(np.mean(F_rep)), 4) if F_rep else None,
                              F_rep_sd_est=round(float(np.mean(F_rep)) / math.sqrt(2) * math.sqrt(math.pi / 2), 4) if F_rep else None,
                              best_per_scen={s: res['scen'][s]['best'] for s in done})
    json.dump(res, open(os.path.join(out, 'summary.json'), 'w'), ensure_ascii=False, indent=1)
    return res


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    if '--analyze' in sys.argv:
        r = analyze(out)
        print(json.dumps(r.get('summary'), ensure_ascii=False, indent=1))
        for s, S in r['scen'].items():
            print(s, S.get('zh'), 'best', S.get('best'), 'gain', S.get('gain_vs_F'), {k: v['J'] for k, v in S.get('sets', {}).items()})
        return
    json.dump(dict(panel=PANEL, scen=SCEN, cf=CF, plan=[tag_of(*p) for p in plan()]), open(os.path.join(out, 'config.json'), 'w'), ensure_ascii=False, indent=1)
    P = plan()
    if '--dry' in sys.argv:
        for s, k, r in P:
            print(tag_of(s, k, r), env_of(s, k))
        print(len(P), 'runs')
        return
    done, base_fail = set(), set()
    if os.path.exists(os.path.join(out, 'runs.jsonl')):
        for l in open(os.path.join(out, 'runs.jsonl')):
            x = json.loads(l)
            done.add(x['tag'])
            if x['k'] == REF and x['r'] == 1 and not x['res'].get('ok'):
                base_fail.add(x['s'])
    for i, (s, k, r) in enumerate(P):
        tag = tag_of(s, k, r)
        if tag in done:
            continue
        if s in base_fail and '--no-base-skip' not in sys.argv:       # 12/19 --no-base-skip：基準組失敗本身是結果（行人情境 F 淨空中止），其餘組照跑。12/16：該情境原權重第一趟就失敗 ⇒ 情境本身不可行，其餘組合不跑
            print('skip %s（%s 原權重失敗）' % (tag, s), flush=True)
            continue
        t_ = time.time()
        res = run_one(tag, env_of(s, k))
        rec = dict(tag=tag, s=s, k=k, r=r, env=env_of(s, k), res=res, wall_s=round(time.time() - t_, 1))
        with open(os.path.join(out, 'runs.jsonl'), 'a') as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + '\n')
        print('%d/%d %s ok=%s T=%s dmin=%s why=%s (%.0f s)' % (i + 1, len(P), tag, res.get('ok'), res.get('T_seg'), res.get('walker_dmin'), res.get('why'), time.time() - t_), flush=True)
        if (i + 1) % 8 == 0:
            analyze(out)
        if k == REF and r == 1 and not res.get('ok'):
            base_fail.add(s)
        if i == 0 and not res.get('ok'):                              # 第一趟（原權重）就失敗 ⇒ 多半是段落設定問題，停下來不要白跑
            print('first run failed, stop', flush=True)
            return
    r = analyze(out)
    print('summary', json.dumps(r.get('summary'), ensure_ascii=False))


if __name__ == '__main__':
    main()
