#!/usr/bin/env python3
"""S1（選配，方法導向規劃 20261127 §四）：底盤選位成本的貢獻——加 S1_NEAREST 開關（預設 0＝原行為，逐字不變）。
S1_NEAREST=1 ⇒ 四類操作在同一組可行候選（同候選生成、導航可達性、IK、關節與淨空檢查）中只依「離目前底盤的距離」排序：
  抽屜把手／筆／俯視觀察站位（drawer_reach）：去掉可操作度 w_sig/σ、淨空獎勵 W_ENV·env、偏航偏好；
  茶几圓柱站位（cyl_reach_map.select／select_motm）：去掉 w_sig/σ；
  移動中抓取沿路選點（drawer_reach、cyl_reach_map 的路徑選點）：只看路程 s_a（路徑上第一個可行點），去掉窗口長、偏航、偏離偏好；
  門把站位（b_d2_node 區域規劃）：可行離門距離區間取離接近中機器人最近的一端（自臥室接近 ⇒ 最大離門距離端 sb_hi），容許半寬 5 mm。
這些檔案在 Isaac 凍結清單內 ⇒ 只在沒有登錄待起跑時套用（K1 跑完後）。重複執行無作用。"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLAG = "S1N = os.environ.get('S1_NEAREST', '0') == '1'                  # S1 選配：只依距離排序可行候選（patches/apply_s1_switch.py；預設 0）\n"


def patch(rel, reps, anchor):
    p = os.path.join(HERE, rel)
    s = open(p, encoding='utf-8').read()
    if 'S1_NEAREST' in s:
        print(rel, 'already'); return
    assert s.count(anchor) == 1, (rel, 'anchor')
    s = s.replace(anchor, anchor + FLAG, 1)
    for old, new in reps:
        assert s.count(old) == 1, (rel, old[:60])
        s = s.replace(old, new)
    open(p, 'w', encoding='utf-8').write(s)
    print(rel, 'applied', len(reps))


patch('drawer_reach.py', [
    ("        sc = w_dist * float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + w_sig / min(g0['sigma'], g1['sigma'])\n",
     "        sc = w_dist * float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + (0.0 if S1N else w_sig / min(g0['sigma'], g1['sigma']))\n"),
    ("        sc = w_dist * (float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + 0.3 * dyaw) + w_sig / min(g['sigma'], gp['sigma']) - W_ENV * gp['env']",
     "        sc = (w_dist * float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float))))) if S1N else w_dist * (float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + 0.3 * dyaw) + w_sig / min(g['sigma'], gp['sigma']) - W_ENV * gp['env']"),
    ("        sc = float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + 0.02 / min(go['sigma'], g['sigma']) - W_ENV * min(go['env'], gp['env'])\n",
     "        sc = float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float)))) + (0.0 if S1N else 0.02 / min(go['sigma'], g['sigma']) - W_ENV * min(go['env'], gp['env']))\n"),
    ("        sc = s_a - 0.5 * L + 0.3 * dyaw + 0.5 * dev\n",
     "        sc = s_a if S1N else s_a - 0.5 * L + 0.3 * dyaw + 0.5 * dev\n"),
], "import numpy as np\n")

patch('cyl_reach_map.py', [
    ("        sc = s_a - 0.5 * L + 0.3 * dyaw + 0.5 * dev\n",
     "        sc = s_a if S1N else s_a - 0.5 * L + 0.3 * dyaw + 0.5 * dev\n"),
    ("            cost = w_dist * (L_ if L_ is not None else float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float))))) + w_sig / max(float(g[2]), 1e-6)\n",
     "            cost = w_dist * (L_ if L_ is not None else float(np.hypot(*(b[:2] - np.asarray(b_now[:2], float))))) + (0.0 if S1N else w_sig / max(float(g[2]), 1e-6))\n"),
    ("            cost = w_dist * (L_ if L_ is not None else float(np.hypot(*(b_start[:2] - np.asarray(b_now[:2], float))))) + w_sig / max(min(fwd[0], bwd[0]), 1e-6)\n",
     "            cost = w_dist * (L_ if L_ is not None else float(np.hypot(*(b_start[:2] - np.asarray(b_now[:2], float))))) + (0.0 if S1N else w_sig / max(min(fwd[0], bwd[0]), 1e-6))\n"),
], "import numpy as np\n")

patch('motm_b/b_d2_node.py', [
    ("                sb_c = round(0.5 * (sb_lo + sb_hi), 4); w = round(max(0.5 * (sb_hi - sb_lo), 0.005), 4)\n",
     "                sb_c = round(0.5 * (sb_lo + sb_hi), 4); w = round(max(0.5 * (sb_hi - sb_lo), 0.005), 4)\n"
     "                if S1N:                                           # S1：最近可行＝自臥室接近的機器人最先到的一端（最大離門距離），容許半寬 5 mm\n"
     "                    sb_c, w = round(float(sb_hi), 4), 0.005\n"),
], "import os\n")
