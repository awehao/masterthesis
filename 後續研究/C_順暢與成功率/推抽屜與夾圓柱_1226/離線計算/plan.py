"""夾著筆推抽屜：整段時間軌跡（手的弧線＋推、底盤同時往出口方向移）能不能做。列出每種底盤終點的淨空、關節速度。"""
import sys, os, math, numpy as np, time
sys.argv=['x']; exec(open('/tmp/claude-1000/s/234175212920/scratchpad/push/reach.py').read().split("t0=time.time()")[0])
import door_clear_door_fast as CF

from door_wbopt import K
SH=0.0373; ZP=0.483; ZT=0.655; GAP=0.03; LEAVE=0.005
mj=lambda u:(lambda x:10*x**3-15*x**4+6*x**5)(min(max(u,0.0),1.0))
def tcp_path(t,To,Tp,p0,z0,x0,x1,q_open=0.2):
    p1=BAR+q_open+SH+GAP; p2=BAR+LEAVE+SH; r=t/To
    z=z0+(ZT-z0)*mj(r/0.45)+(ZP-ZT)*mj((r-0.55)/0.45); p=p0+(p1-p0)*mj((r-0.2)/0.6)+(p2-p1)*mj((t-To)/Tp); x=x0+(x1-x0)*mj((r-0.2)/0.6)
    return p,x,z
def evalp(b0,b2,flip,To=2.8,Tp=2.0,z0=0.51,p0=0.262,x0=0.0,x1=0.0,n=24):
    """b＝(p,側,偏航差 rad)"""
    prev=None; out=[]; T=To+Tp
    for t in np.linspace(0,T,n+1):
        s=mj(t/T); b_=[b0[i]+s*(b2[i]-b0[i]) for i in range(3)]; p,x,z=tcp_path(t,To,Tp,p0,z0,x0,x1)
        b=np.r_[o+b_[0]*pu+b_[1]*n_,yf+b_[2]]; Tt=tcp(p,x,z,flip)
        if prev is None:
            g=M.ik(Tt,b)
            if g is None: return None,('IK 起點',)
            q=np.asarray(g[0],float); sm=float(g[2])
        else:
            q,r,sm=DFK.ik_closure_fc(Tt,b,prev); q=np.asarray(q,float); q=prev+((q-prev+math.pi)%(2*math.pi)-math.pi)
            if r>1e-4 or sm<0.02: return None,('IK',round(t,2),round(p,3),round(z,3),round(float(sm),3))
        qo=min(0.2,max(0.0,p-SH-BAR)) if t>To else 0.2
        D.set_open(qo); c=CF.clear_door_fast(np.r_[b,q,math.radians(85.0)],M._T_WH0)
        lim=float(min((q-np.asarray(M.LIM.lower)).min(),(np.asarray(M.LIM.upper)-q).min()))
        out.append([t,p,z,1e3*c['env'],1e3*c['base'],1e3*c['self'],sm,lim,*q]); prev=q
        if c['env']<0.006 or c['self']<0.005 or c['base']<0.03 or lim<0.05: return None,('淨空',round(t,2),round(p,3),round(z,3),round(1e3*c['env'],1),round(1e3*c['base'],1),round(1e3*c['self'],1),round(lim,2),c['who']['env'])
    return np.array(out),None
n_=n
if __name__=='__main__':
    t0=time.time(); res=[]
    for fl in(False,True):
        for p2 in(0.72,0.76,0.80):
            for l2 in(-0.2,-0.1,0.0,0.1,0.2):
                for dy in(0.0,math.radians(30),math.radians(-30)):
                    r,e=evalp((0.712,-0.034,0.0),(p2,l2,dy),fl)
                    if r is not None:
                        qd=np.abs(np.diff(r[:,8:],axis=0)/np.diff(r[:,0])[:,None]).max(); res.append((fl,p2,l2,round(math.degrees(dy)),r[:,3].min(),r[:,4].min(),r[:,5].min(),r[:,6].min(),r[:,7].min(),qd))
    print('可行',len(res),'%.1f s'%(time.time()-t0))
    for x in sorted(res,key=lambda x:x[-1])[:24]: print('翻' if x[0] else '正','終點 退 %.2f 側 %+.1f 轉 %+d° | env %.0f 底盤 %.0f 自碰 %.1f σ %.2f 限位 %.2f | 關節最快 %.2f rad/s'%x[1:])
