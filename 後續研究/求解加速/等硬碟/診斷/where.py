# 抽樣：車道 1 的控制計算程序停住 >25 ms 時，停在哪個核心函式、是不是在排隊等 CPU（只讀 /proc）
import os,sys,time,glob,subprocess
out=open(sys.argv[1],'a',buffering=1); tend=time.time()+float(sys.argv[2])
def find():
    r=[]
    for p in glob.glob('/proc/[0-9]*'):
        try:
            c=open(p+'/cmdline').read()
            if 'live4/world_d2_node.py' in c: r.append(int(p[6:]))
        except Exception: pass
    return r
def rd(p,t,f):
    try: return open('/proc/%d/task/%d/%s'%(p,t,f)).read()
    except Exception: return ''
st={}; last=0; T=[]
while time.time()<tend:
    now=time.perf_counter()
    if now-last>3:
        last=now; P=find(); new=[]
        # 只看 CPU 用最多的子程序（控制計算程序）
        C=[]
        for p in P:
            s=rd(p,p,'schedstat').split()
            if s: C.append((int(s[0]),p))
        for c,p in C:
            k=st.setdefault(('cpu',p),[c,0]); k[1]=c-k[0]; k[0]=c
        C.sort(key=lambda a:-st[('cpu',a[1])][1]); T=[(p,p) for _,p in C[:3]]
    for p,t in T:
        s=rd(p,t,'schedstat').split()
        if not s: continue
        cpu,dl=int(s[0]),int(s[1]); k=st.get((p,t))
        if k is None: st[(p,t)]=[cpu,now,dl,{}]; continue
        if cpu-k[0]>300000:   # 有在算（>0.3 ms）
            d=(now-k[1])*1e3
            if d>25 and len(k[3]): out.write('%.3f pid=%d 停 %.0f ms 排隊 %.1f ms %s\n'%(now,p,d,(dl-k[2])/1e6,dict(k[3])))
            k[0],k[1],k[2],k[3]=cpu,now,dl,{}
        else:
            stt=rd(p,t,'stat').rsplit(')',1)[-1].split()[:1]; w=rd(p,t,'wchan') or '-'
            key=(stt[0] if stt else '?')+':'+w; k[3][key]=k[3].get(key,0)+1
    time.sleep(0.004)
