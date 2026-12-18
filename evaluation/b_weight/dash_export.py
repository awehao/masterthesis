"""rl_4 訓練看板資料匯出：第一階段最終比較（final1.csv）＋第二階段每趟（rl4s2_episodes.csv）。
用法：dash_export.py 輸出資料夾 [rl_4s2b]（第二個參數是第二階段資料夾名，預設 rl_4s2b）。
J 同評分式（以同位置無行人 F 為基準）＋淨空（<0.30 m 加 0.5）＋即時性（>50 ms 每 1% 加 0.2）；失敗記 3.0。"""
import csv
import glob
import json
import os
import sys

import numpy as np

B = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究', 'B_學習式權重')
OUT = sys.argv[1]
RUN = sys.argv[2] if len(sys.argv) > 2 else 'rl_4s2b'
LOC = dict(ct='茶几', ea='邊桌 A', eb='邊桌 B')
SHORT = dict(F='F', P6='P6', z='RL4-zero', r4='RL4', g0='g0', g1='g1')
SET = dict(F='F（原速）', P6='P6（放盒＋收臂 ×1.5）', z='RL4-zero', r4='RL4（抓取也由 RL 決定）', g0='g0（抓取原速＋RL 放盒收臂）', g1='g1（新選位＋原速抓取）')
CTX = dict(ct='茶几', ea='邊桌 A', ctw='茶几＋行人', eaw='邊桌 A＋行人', eval_p1='評估：茶几＋行人 t0 39', eval_eaw='評估：邊桌 A＋行人 t0 75')

os.makedirs(OUT, exist_ok=True)
s = json.load(open(os.path.join(B, 'scenario_panel_rl4final2_1', 'summary.json')))
with open(os.path.join(OUT, 'final1.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['location', 'set_key', 'short', 'set', 'J', 'n', 'n_fail', 'time_ratio', 'smooth_ratio'])
    for loc in ('ct', 'ea', 'eb'):
        for k, v in s['scen'][loc]['sets'].items():
            w.writerow([LOC[loc], k, SHORT[k], SET[k], v['J'], v['n'], v['n_fail'], round(float(np.mean(v['t'])), 4), round(float(np.mean(v['s'])), 4)])

R = os.path.join(B, RUN)
ref = json.load(open(os.path.join(R, 'config.json')))['ref']
rows = []
for line in open(os.path.join(R, 'episodes.jsonl')):
    e = json.loads(line)
    rf = ref[e['loc']]
    sc = json.load(open(os.path.join(R, 'scores', e['tag'] + '.json')))
    if e['ok']:
        t = e['T'] / rf['T_F']
        sm = 0.5 * (e['jb'] / rf['jb_F'] + e['ja'] / rf['ja_F'])
        J = t + 0.3 * sm + 0.2 * (e['ep'] or rf['e_F']) / rf['e_F']
        if e['wd'] is not None and e['wd'] < 0.30:
            J += 0.5
        tk = sc.get('ticks') or {}
        if tk.get('n'):
            J += 0.2 * 100.0 * tk['over50'] / tk['n']
    else:
        t = sm = None
        J = 3.0
    dec = {}
    for lf in glob.glob(os.path.join(R, 'logs', e['tag'] + '.*.jsonl')):
        for ln in open(lf):
            d = json.loads(ln)
            dec.setdefault(d['ph'], d)
    fb = dec['bin']['f'] if 'bin' in dec else None
    fs = dec['stow']['f'] if 'stow' in dec else None
    rows.append([e['k'] + 1, '訓練' if e['kind'] == 'train' else '評估', CTX.get(e['ctx'], e['ctx']), LOC[e['loc']], '有' if e['t0'] else '無', e['t0'] or '',
                 1 if e['ok'] else 0, round(J, 4), '' if t is None else round(t, 4), '' if sm is None else round(sm, 4), '' if e['wd'] is None else e['wd'], fb, fs])
with open(os.path.join(OUT, 'rl4s2_episodes.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['episode', 'kind', 'context', 'location', 'walker', 'walker_t0', 'ok', 'J', 'time_ratio', 'smooth_ratio', 'walker_dmin', 'f_bin', 'f_stow'])
    w.writerows(rows)
print(len(rows), 'episodes')

# 第二階段 b 最終比較逐趟（final2.csv，來自 rl_4s2b/final_analysis.json；J 只算成功趟，失敗留空）
FA = os.path.join(R, 'final_analysis.json')
if os.path.exists(FA):
    fa = json.load(open(FA))
    SC = dict(p1='茶几＋行人 t0 39', ctw='茶几種子 7＋行人', eaw='邊桌 A＋行人 t0 75', ct='茶几', ea='邊桌 A', eb='邊桌 B')
    S2SET = dict(F='F（原速）', P6='P6（放盒＋收臂 ×1.5）', g0='g0（第一階段策略）', s2='RL（第二階段 b）', h2='h2（手寫規則）')
    S2SHORT = dict(F='F', P6='P6', g0='g0', s2='RL', h2='h2')
    PH = dict(grasp='抓取', bin='放盒', stow='收臂', out='出發')
    with open(os.path.join(OUT, 'final2.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['scenario_key', 'scenario', 'walker', 'set_key', 'short', 'set', 'run', 'ok', 'J', 'T_s', 'binstow_s', 'walker_dmin_binstow', 'fail_phase'])
        for sk, lab in SC.items():
            for k, v in fa['scen'][sk]['sets'].items():
                for r in v['runs']:
                    w.writerow([sk, lab, '有' if sk in ('p1', 'ctw', 'eaw') else '無', k, S2SHORT[k], S2SET[k], r['tag'].rsplit('_', 1)[1], 1 if r['ok'] else 0,
                                '' if r['J'] is None else r['J'], '' if r['T'] is None else round(r['T'], 2), '' if r['binstow'] is None else r['binstow'],
                                '' if r['dmin_binstow'] is None else r['dmin_binstow'], '' if r['ok'] else PH.get(r['fail_at'], r['fail_at'] or '')])
    print('final2 rows written')
