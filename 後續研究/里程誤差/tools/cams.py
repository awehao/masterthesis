# 伸手夾圓柱途中：兩台相機量到的圓柱位置跟真值差多少（依離合爪的時間分段）；同一段時間地圖定位的修正量（里程在模擬裡是真值 ⇒ map←odom 就是定位誤差）變了多少
import json, re, sys, math, numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; rows=[]; L=[]
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
for R in map(int,sys.argv[1:]):
    try: d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); tr=json.load(open(B%R+'truth.json'))
    except Exception as e: print(R,'缺',str(e)[:60]); continue
    F=d if isinstance(d,list) else d.get('frames',d); m=re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup)
    if not m or '"what": "pick_start"' not in w: continue
    te=float(m.group(1)); i=w.index('"what": "pick_start"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:])
    if not m: continue
    tc=float(m.group(1)); g=np.array([float(x) for x in re.search(r'"T_grasp": \[([-\d.]+), ([-\d.]+)',w).groups()])
    ob=[(f['t_obs'],f.get('src') or 'wrist',f['cyl'].get('p'),f['cyl'].get('info',{}).get('n',0),f['q'],f.get('map_odom_latest_at_capture')) for f in F if f.get('t_obs') is not None and 'cyl' in f and te-1.5<=f['t_obs']<=tc+0.05]
    ok=[x for x in ob if x[2] is not None]
    late=np.median(np.array([x[2] for x in ok if x[0]<=te+0.05])[:, :2],0) if any(x[0]<=te+0.05 for x in ok) else None
    rows.append((R,te,tc,ok,late)); mo=[(x[0],x[5][1:4]) for x in ob if x[5] is not None]
    if mo:
        A=np.array([np.r_[a,b] for a,b in mo]); a0=A[np.searchsorted(A[:,0],te).clip(0,len(A)-1)]; k=slice(None)
        # 若控制器用「地圖修正過的位置」：物體在 te 時記成地圖座標，合爪時換回車身會差多少
        qb=np.array([x[4][:3] for x in ob if x[5] is not None]); E=[]
        for r_,q_ in zip(A,qb):
            p0=T(a0[1:4])@np.r_[late if late is not None else ok[0][2][:2],1.0]; p1=np.linalg.inv(T(r_[1:4]))@p0; E.append(np.hypot(*(p1[:2]-(late if late is not None else ok[0][2][:2]))))
        L.append((R,np.hypot(*A[:,1:3].T).max()*1000,np.degrees(np.abs(A[:,3]).max()),E[-1]*1000,max(E)*1000,np.array(E)*1000))
print('趟數',len(rows))
import collections; Q=collections.defaultdict(list)
for R,te,tc,ok,late in rows:
    ref=None
    b=np.array([x[2] for x in ok if x[1]=='base'])
    if not len(b): continue
    ref=np.median(b[:, :2],0)
    for x in ok:
        k=min(int((tc-x[0])//1.0),9); Q[(x[1],k)].append(np.r_[1000*(np.array(x[2][:2])-ref),x[3]])
print('量測減去整段機身相機中位數（mm，前後左右不分）：相機、離合爪秒 → 筆數、中位、95%、最大')
for key in sorted(Q): v=np.array(Q[key]); e=np.hypot(v[:,0],v[:,1]); print('  %-6s %d–%d s  %4d  %5.1f %5.1f %6.1f  點數中位 %d'%(key[0],key[1],key[1]+1,len(v),np.median(e),np.percentile(e,95),e.max(),np.median(v[:,2])))
E=np.array([[x[1],x[2],x[3],x[4]] for x in L]); print('地圖定位：伸手期間偏移最大 mm／度（中位、最差）',np.round([np.median(E[:,0]),E[:,0].max(),np.median(E[:,1]),E[:,1].max()],2)); print('只看一次、控制用地圖修正過的位置 ⇒ 合爪時抓取點偏 mm：中位 %.1f、95%% %.1f、最差 %.1f；途中最大：中位 %.1f、最差 %.1f'%(np.median(E[:,2]),np.percentile(E[:,2],95),E[:,2].max(),np.median(E[:,3]),E[:,3].max()))
