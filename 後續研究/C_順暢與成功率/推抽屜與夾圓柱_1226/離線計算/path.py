"""夾著筆推抽屜：手的高度改 0.479（相機支架在橫桿上方，外殼下緣頂到橫桿）。看底盤不動時整段 抬高→退過面板→放低→往前推 做不做得到、關節要轉多快。"""
import sys, os, math, numpy as np, time
sys.argv=['x']; exec(open('/tmp/claude-1000/s/234175212920/scratchpad/push/reach.py').read().split("t0=time.time()")[0])
import door_clear_door_fast as CF
from door_wbopt import K
SH=0.0373; ZP=0.479
def run(p0,z0,pb,la,flip,x0=0.0,verbose=False,Zt=0.655,p1=None):
    p1=BAR+0.2+SH+0.03 if p1 is None else p1; p2=BAR+SH-0.003
    pts=[(p0,z0)]
    # 抬高 → 退 → 放低 → 推（折線取樣）
    def seg(a,b,n): return [(a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u) for u in np.linspace(0,1,n+1)[1:]]
    A=(p0,z0);B=(p0,Zt);C=(p1,Zt);Dn=(p1,ZP);E=(p2,ZP)
    path=[A]+seg(A,B,5)+seg(B,C,6)+seg(C,Dn,5)+seg(Dn,E,8); lab=['夾筆']+['抬高']*5+['退過面板']*6+['放低']*5+['推']*8
    b=np.r_[o+pb*pu+la*n,yf]; prev=None; out=[]
    for (p,z),l in zip(path,lab):
        T=tcp(p,x0,z,flip)
        if prev is None:
            g=M.ik(T,b)
            if g is None: return None,('IK',l,p,z)
            q=np.asarray(g[0],float); sm=float(g[2])
        else:
            q,r,sm=DFK.ik_closure_fc(T,b,prev); q=np.asarray(q,float); q=prev+((q-prev+math.pi)%(2*math.pi)-math.pi)
            if r>1e-4 or sm<0.02: return None,('IK',l,round(p,3),round(z,3),round(float(r),4),round(float(sm),3))
        qo=min(0.2,max(0.0,p-SH-BAR)) if l=='推' else 0.2
        D.set_open(qo); c=CF.clear_door_fast(np.r_[b,q,math.radians(85.0)],M._T_WH0)
        lo,hi=np.asarray(M.LIM.lower,float),np.asarray(M.LIM.upper,float); lim=float(min((q-lo).min(),(hi-q).min()))
        out.append((l,p,z,q,1e3*c['env'],1e3*c['base'],1e3*c['self'],sm,lim,c['who']['env'])); prev=q
        if c['env']<0.005 or c['self']<0.005 or c['base']<0.02 or lim<0.02: return None,('淨空',l,round(p,3),round(z,3),round(1e3*c['env'],1),round(1e3*c['base'],1),round(1e3*c['self'],1),round(lim,3),c['who']['env'])
    return out,None
t0=time.time()
ok=0
for pb in np.arange(0.66,0.90,0.03):
    for la in(-0.2,-0.1,0.0,0.1,0.2):
        for fl in(False,True):
            r,e=run(0.262,0.50,pb,la,fl)
            if r is not None:
                Q=np.array([x[3] for x in r]); ok+=1
                print('底盤 %.2f 側 %+.1f %s 可行 | 最小 env %.0f self %.0f σ %.2f 限位 %.2f | 各段最大關節位移 抬 %.2f 退 %.2f 放 %.2f 推 %.2f rad'%(pb,la,'翻' if fl else '正',min(x[4] for x in r),min(x[6] for x in r),min(x[7] for x in r),min(x[8] for x in r),np.abs(Q[5]-Q[0]).max(),np.abs(Q[11]-Q[5]).max(),np.abs(Q[16]-Q[11]).max(),np.abs(Q[24]-Q[16]).max()))
            elif la==0.0: print('底盤 %.2f 側 %+.1f %s 不行：%s'%(pb,la,'翻' if fl else '正',e))
print(ok,'%.1f s'%(time.time()-t0))
