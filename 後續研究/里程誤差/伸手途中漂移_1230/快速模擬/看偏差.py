"""快速模擬：合爪指令那一刻，圓柱在夾爪左右方向偏多少 mm、圓柱段的手臂急動。用法：看偏差.py（讀同資料夾 runs.jsonl）"""
import json, sys, math, os, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K = P.K
D = M + 'evaluation/results/motm_direct/d2/'; here = os.path.dirname(os.path.abspath(__file__))
print('| 趟 | 成功 | 左右偏 mm | 前後偏 mm | 更新次數 | 圓柱段手臂急動 | 整趟手臂急動 |\n|---|---|---|---|---|---|---|')
for l in sorted(open(sys.argv[1] if len(sys.argv) > 1 else here + '/runs.jsonl'), key=lambda s: json.loads(s)['tag'][4:] + json.loads(s)['tag'][:3]):
    j = json.loads(l); t = j['tag']; z = np.load(D + t + '_stub.npz'); L = z[z.files[0]]; w = json.load(open(D + t + '_d2w.json')); ev = w['events'] + (w.get('ctrl_events') or [])
    n = sum(e['what'] == 'pick_retarget' for e in ev); sh = np.where((L[1:, 16] < .0085) & (L[:-1, 16] >= .0085))[0] + 1; i = None      # 手指開始合的那幾步；圓柱那次＝手離圓柱 5 cm 內
    for k in sh:
        T = K.fk(L[k, 1:10], 'link_tcp'); cy = L[max(k - 5, 0), 17:19]
        if np.hypot(*(cy - T[:2, 3])) < .05: i = k; break
    if i is None: print('|', t, '| 沒有合爪 |'); continue
    d = cy - T[:2, 3]; print('|', ' | '.join(map(str, (t, '是' if j['ok'] else '否', round(1e3 * float(T[:2, 1] @ d), 1), round(1e3 * float(T[:2, 2] @ d), 1), n, (j['ops'].get('cyl') or {}).get('jerk_arm_rms'), round(j['jerk_arm_rms'], 2)))), '|')
