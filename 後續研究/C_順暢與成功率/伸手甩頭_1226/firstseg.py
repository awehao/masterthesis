# 每趟開門第一段的結果：成敗次數、門軸估計、底盤目標
import glob, json, re, sys, os
pat = sys.argv[1:]
files = []
for p in pat: files += glob.glob(p)
rows = []
for f in sorted(files, key=os.path.getmtime):
    ap = None; res = []; bind = None
    try:
        with open(f, errors='ignore') as fh:
            for ln in fh:
                if '"app_start"' in ln:
                    m = re.search(r'"base_goal": \[([^\]]+)\]', ln); h = re.search(r'"hinge": \[([^\]]+)\]', ln)
                    ap = ([float(x) for x in m.group(1).split(',')] if m else None, [float(x) for x in h.group(1).split(',')] if h else None)
                elif '"first_segment_result"' in ln:
                    m = re.search(r'"feasible": (true|false)', ln); q = re.search(r'"failed": \[([^\]]*)\]', ln); w = re.search(r'"wall_s": ([0-9.]+)', ln)
                    res.append((m.group(1) == 'true', q.group(1).replace('"', '') if q else '', float(w.group(1)) if w else None))
                elif '"bind_committed"' in ln: bind = True
                if bind and res: break
    except OSError: continue
    if not res: continue
    name = os.path.basename(f).replace('.world.log', '') if 'motm_direct' in f else f.split('/')[-2][-3:]
    rows.append((name, ap, res, bind))
nb = 0
for n, ap, res, bind in rows:
    bad = [r for r in res if not r[0]]
    if bad or not bind:
        nb += 1
        print(n, 'bind' if bind else 'NO-BIND', 'goal', None if not ap or not ap[0] else [round(x, 4) for x in ap[0]], 'hinge', None if not ap or not ap[1] else [round(x, 4) for x in ap[1]], ' | '.join(('ok' if r[0] else 'x:' + r[1]) + ' %.2f' % r[2] for r in res))
print('runs', len(rows), 'with a rejected first segment', nb, 'no bind', sum(1 for r in rows if not r[3]))
