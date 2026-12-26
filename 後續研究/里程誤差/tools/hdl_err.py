# 抽屜把手：每筆量測（機身／手腕相機）離真的把手桿中心差多少，依離合爪時間分段；沿桿方向（可以差多）與垂直桿方向（不能差）分開
import json, re, sys, math, numpy as np, collections
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; TR={'A':(-4.83,10.3,math.pi/2),'B':None}
LAY={}; PO={}
import glob
for l in open('/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/isaac.jsonl'):
    r=json.loads(l); LAY[r['run']]=r.get('lay') or r.get('layout') or ('B' if 'B' in str(r.get('args','')) else None)
Q=collections.defaultdict(list); G=[]
for R in map(int,sys.argv[1:]):
    try: d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read()
    except Exception as e: print(R,str(e)[:50]); continue
    F=d if isinstance(d,list) else d.get('frames',d); m0=re.search(r'\{"t": ([\d.]+)[^\n]*?"what": "dr_handle_vision"[^\n]*',sup); i=w.find('"kind": "drawer"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]) if i>=0 else None
    if not m or not m0: continue
    t0,tc=float(m0.group(1)),float(m.group(1)); ob=[]
    for f in F:
        h=f.get('hdl')
        if not h or h.get('origin') is None or f.get('t_obs') is None or not t0-1.5<=f['t_obs']<=tc: continue
        y=h['yaw']; b=np.array([h['origin'][0]+math.sin(y)*0.2122, h['origin'][1]-math.cos(y)*0.2122]); ob.append((f['t_obs'],f.get('src') or 'wrist',b,y,h['info'].get('seen_len'),h['info'].get('yaw_src')))
    if len(ob)<3: continue
    xx=np.median(np.array([o[2] for o in ob]),0); tr=(-4.6178,10.3,math.pi/2) if xx[0]<0 else None
    G.append((R,tuple(np.round(xx,3)),round(np.median([o[3] for o in ob]),3)))
    if tr is None: tr=PO.get('B')
    if tr is None: continue
    n=np.array([math.sin(tr[2]),-math.cos(tr[2])]); u=np.array([math.cos(tr[2]),math.sin(tr[2])])       # n＝垂直櫃面（伸手方向）、u＝沿桿
    for t,s,b,y,L,ys in ob:
        e=b-np.array(tr[:2]); Q[(s,min(int(tc-t),12))].append((1000*e@n,1000*e@u,math.degrees(y-tr[2]),L or 0))
print(G[:3],len(G)); print('相機 離合爪秒 筆數｜前後（伸手方向）中位 [5%,95%]｜沿桿 中位 [5%,95%]｜角度 中位 [5%,95%]｜看到的桿長中位')
for k in sorted(Q): v=np.array(Q[k]); p=lambda j: '%6.1f [%6.1f,%6.1f]'%(np.median(v[:,j]),*np.percentile(v[:,j],[5,95])); print('  %-6s %2d–%2d %4d｜%s｜%s｜%s｜%.2f m'%(k[0],k[1],k[1]+1,len(v),p(0),p(1),p(2),np.median(v[:,3])))
