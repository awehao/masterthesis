# 伸手夾圓柱各階段的時刻（相對 pick_start）：快速模擬 TAG 或 Isaac 趟號
import sys, json, re
D='/home/howardchen/masterthesis/evaluation/'
for a in sys.argv[1:]:
    f=(D+'runs/m8house_d2_unified_%s/world.log'%a) if a.isdigit() else D+'results/motm_direct/d2/%s.world.log'%a
    t0=None; o={}
    for l in open(f,errors='ignore'):
        m=re.search(r'"t": ([0-9.]+)',l)
        if not m: continue
        t=float(m.group(1))
        if '"pick_start"' in l and t0 is None: t0=t; 
        if t0 is None: continue
        if '"pick_base_arrived"' in l: o.setdefault('到站',t-t0)
        if '"pick_line_start"' in l: o.setdefault('直線',t-t0)
        for p in ('CLOSE','CONFIRM','LIFT','VERIFY','BIN_STOW'):
            if '"phase": "%s"'%p in l and '"pick_phase"' in l: o.setdefault(p,t-t0)
        if 'BIN_STOW' in o: break
    print('%-8s'%a,' '.join('%s %.2f'%(k,v) for k,v in o.items()),' 合爪→抬起 %.2f'%(o.get('LIFT',9e9)-o.get('CLOSE',0)))
