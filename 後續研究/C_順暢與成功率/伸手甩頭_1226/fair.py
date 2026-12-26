# 公平比較：從「離抓取站位剩 D m」起算，到抵達（剩 0.10 m）、開始閉爪、抬起 各幾秒；另列最靠近家具的距離與停住時間
import sys,re,glob,math,numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
print('%-9s | 起點剩m | 1.4→1.0→0.6→0.3→0.1 m 各段秒數 | 1.4 m→閉爪 | →抬起 | 慢於5cm/s 秒(1.4 m 到閉爪) | 行人最近 m(時刻)'%'趟')
for tag in sys.argv[1:]:
    try:
        w=open(D+tag+'.world.log',errors='ignore').read(); z=np.load(D+tag+'_d2w.npz',allow_pickle=True)
    except Exception as e: print(tag,'缺',e); continue
    r=z['rows'].astype(float); T=r[:,0]
    m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_start".*?"base_goal": \[([-\d.]+), ([-\d.]+)',w)
    if not m: print(tag,'無 pick_start'); continue
    t0,bx,by=map(float,m.groups())
    mc=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[m.start():]); ml=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "LIFT"',w[m.start():])
    tc=float(mc.group(1)) if mc else float('nan'); tl=float(ml.group(1)) if ml else float('nan')
    i0=np.searchsorted(T,t0-6); d=np.hypot(r[:,1]-bx,r[:,2]-by)
    def first(x):
        k=np.where((T>t0-6)&(d<=x))[0]; return T[k[0]] if len(k) else float('nan')
    ts=[first(x) for x in (1.4,1.0,0.6,0.3,0.1)]
    k=(T>=ts[0])&(T<=tc); t_=T[k]; p=r[k,1:3]
    v=np.hypot(*(np.gradient(p[:,0],t_),np.gradient(p[:,1],t_))); v=np.convolve(v,np.ones(20)/20,'same'); slow=float((v<0.05).sum()*np.median(np.diff(t_)))
    print('%-9s | %5.2f | %s | %5.2f | %5.2f | %4.1f'%(tag,d[np.searchsorted(T,t0)],' '.join('%5.2f'%(b-a) for a,b in zip(ts[:-1],ts[1:])),tc-ts[0],tl-ts[0],slow))
