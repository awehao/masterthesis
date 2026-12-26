# 一趟更新測試：里程實際偏移（每 0.5 s） vs 監督節點算出的更新量；最後一筆量測離合爪多久
import json, re, sys, math, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
for a in sys.argv[1:]:
    j=json.load(open(D+a+'_stub.json')); w=open(D+a+'.world.log',errors='ignore').read(); sup=open(D+a+'.sup.log',errors='ignore').read(); L=np.array(j['odo']['log']); cx=j['cyl']['xy0']; p=np.r_[cx,1.0]
    te=float(re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup).group(1)); i=w.find('"what": "pick_start"'); tc=float(re.search(r'"t": ([\d.]+), "n": (\d+), "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]).group(1))
    rel=lambda t: (lambda r: T(r[4:7])@np.linalg.inv(T(r[1:4])))(L[min(np.searchsorted(L[:,0],t),len(L)-1)])
    # 控制端里程座標裡，圓柱「現在」應該在哪裡（相對估計時）
    q0=rel(te)@p; f=lambda t: 1000*(rel(t)@p-q0)[:2]; U=[(float(m.group(1)),float(m.group(2)),float(m.group(3))) for m in re.finditer(r'\{"t": ([\d.]+), "what": "pick_upd", "d_mm": \[([-\d.]+), ([-\d.]+)\]',sup)]
    print(a,'估計',te,'合爪',tc); print('  更新（時刻：算出 → 當時真的偏移）', '; '.join('%.1f：%.1f,%.1f → %.1f,%.1f'%((u[0],u[1],u[2])+tuple(f(u[0]))) for u in U)); print('  合爪時真的偏移 %.1f,%.1f；前 0.5/1/1.5/2 s：'%tuple(f(tc)), ' '.join('%.1f,%.1f'%tuple(f(tc-d)) for d in (0.5,1,1.5,2)))
