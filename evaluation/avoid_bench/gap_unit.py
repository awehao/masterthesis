import sys,math,numpy as np
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
import gap_block as G
n=720; am,ai=-math.pi,2*math.pi/n
def scan(q,walls,rmax=8.0):            # walls：線段；沒打到＝inf
    b=q[2]+am+ai*np.arange(n); R=np.full(n,np.inf)
    for (x1,y1,x2,y2) in walls:
        d=np.c_[np.cos(b),np.sin(b)]; e=np.array([x2-x1,y2-y1]); p=np.array([x1-q[0],y1-q[1]])
        den=d[:,0]*e[1]-d[:,1]*e[0]
        with np.errstate(all='ignore'):
            t=(p[0]*e[1]-p[1]*e[0])/den; u=(p[0]*d[:,1]-p[1]*d[:,0])/den
        ok=(t>0)&(u>=0)&(u<=1)&(t<rmax); R[ok]=np.minimum(R[ok],t[ok])
    return R
# 縫寬 0.80 m 在 x=1，後面是空的（光束不回來）；車停在 x=0.55
W=[(1,0.40,1,3),(1.2,0.40,1.2,3),(1,0.40,1.2,0.40),(1,-0.40,1,-3),(1.2,-0.40,1.2,-3),(1,-0.40,1.2,-0.40)]
g=G.GapBlock(); q=np.array([0.45,0,0.]); goal=(6.0,0.0); path=np.c_[np.linspace(0.45,6,60),np.zeros(60)]
R=scan(q,W); t=0; hit=None
while t<12 and hit is None:
    if g.update(t,q,goal,path,t,G.static_pts(q,R,am,ai),()): hit=t
    t+=0.1
print('畫牆時刻',hit,g.log[-1])
out=g.apply(q,R,am,ai); f=np.abs(am+ai*np.arange(n))<0.3
print('正前方光束：真實沒回來 %d 條；畫牆後變成 %.2f–%.2f m'%(np.isinf(R[f]).sum(),np.nanmin(out[f]),np.max(out[f][np.isfinite(out[f])])))
# 撤牆：沒有新路徑 4 秒以上
t1=t+4.2; g.update(t1,q,goal,path,t,G.static_pts(q,R,am,ai),())
print('撤牆',g.log[-1],' 牆數',len(g.walls))
o2=g.apply(q,R,am,ai); print('撤牆後正前方沒回來的光束剩 %d 條，補成 %.1f m 的 %d 條；其他光束有改到的 %d 條'%(np.isinf(o2[f]).sum(),G.FAR,(o2==G.FAR).sum(),int((np.isfinite(R)&(o2!=R)).sum())))
g.update(t1+5.5,q,goal,path,t1+5.5,G.static_pts(q,R,am,ai),()); o3=g.apply(q,R,am,ai); print('5.5 秒後完全照原樣：',np.array_equal(o3,R))
