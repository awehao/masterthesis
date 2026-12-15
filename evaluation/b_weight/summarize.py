#!/usr/bin/env python3
"""搜尋結果摘要：python3 summarize.py <搜尋資料夾> [前幾名，預設 8]。依 J 排序列出倍率、各情境時間與成本分項；並列每代最佳與平均。"""
import json
import os
import sys

out = sys.argv[1]
top = int(sys.argv[2]) if len(sys.argv) > 2 else 8
E = [json.loads(x) for x in open(os.path.join(out, 'evals.jsonl')) if x.strip()]
print('共 %d 組候選' % len(E))
gens = sorted({e['gen'] for e in E})
for g in gens:
    J = [e['J'] for e in E if e['gen'] == g]
    print('第 %d 代：%d 組，最佳 J %.3f，中位 %.3f，失敗組 %d' % (g, len(J), min(J), sorted(J)[len(J) // 2], sum(1 for e in E if e['gen'] == g and not all(e['ok']))))
print()
print('%-6s %-7s %-34s %-22s %s' % ('代#', 'J', '倍率', 'T_seg（各情境）', '分項（時間比／平順比／閉爪比）'))
for e in sorted(E, key=lambda e: e['J'])[:top]:
    m = e['mult']
    ms = ','.join('%s%.2f' % (k, m[k]) for k in ('kq', 'kb', 'ka', 'kw')) if 'kq' in m else json.dumps(m)
    pt = ' '.join('%s/%s/%s' % (p.get('t'), p.get('s'), p.get('e')) if not p.get('fail') else 'FAIL' for p in e['parts'])
    print('%-6s %-7.3f %-34s %-22s %s' % ('%d#%d' % (e['gen'], e['i']), e['J'], ms, e['T'], pt))
