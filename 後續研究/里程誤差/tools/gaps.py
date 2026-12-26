# 只用手腕、只用機身、兩台一起：伸手夾圓柱途中最長多久沒量到、那段車走多遠；最後一次量到之後車還要走多遠（手腕深度下限 zmin：0.08＝模擬相機、0.20＝實機深度相機）
import json, re, sys, math, numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; O={}
for R in map(int,sys.argv[1:]):
    try: d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)
    except Exception: continue
    F=d if isinstance(d,list) else d.get('frames',d); m=re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup)
    if not m or '"what": "pick_start"' not in w: continue
    te=float(m.group(1)); i=w.index('"what": "pick_start"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:])
    if not m: continue
    tc=float(m.group(1)); s=np.r_[0,np.cumsum(np.hypot(*np.diff(r[:,1:3],axis=0).T))]; at=lambda t: s[min(np.searchsorted(r[:,0],t),len(s)-1)]
    ob=[]
    for f in F:
        if f.get('t_obs') is None or 'cyl' not in f or f['cyl'].get('p') is None or not te-0.5<=f['t_obs']<=tc: continue
        p=np.r_[f['cyl']['p'],1.0]; z=(np.linalg.inv(np.array(f['cam_T_fk']))@p)[2]; ob.append((f['t_obs'],f.get('src') or 'wrist',z))
    for nm,ok in (('只用手腕 0.08',lambda x:x[1]!='base' and x[2]>=0.08),('只用手腕 0.20',lambda x:x[1]!='base' and x[2]>=0.20),('只用機身',lambda x:x[1]=='base'),('兩台 0.08',lambda x:x[1]=='base' or x[2]>=0.08),('兩台 0.20',lambda x:x[1]=='base' or x[2]>=0.20)):
        T=[te]+[x[0] for x in ob if ok(x) and x[0]>te]+[tc]; g=np.diff(T); k=int(np.argmax(g)); O.setdefault(nm,[]).append((g[k],at(T[k+1])-at(T[k]),tc-T[-2],at(tc)-at(T[-2])))
print('%-14s %s'%('','最長空窗 秒｜那段車走 m｜最後一次量到離合爪 秒｜車還要走 m （中位／最差）'))
for k,v in O.items(): A=np.array(v); print('%-14s '%k+'   '.join('%.2f／%.2f'%(np.median(A[:,j]),A[:,j].max()) for j in range(4)), len(A),'趟')
