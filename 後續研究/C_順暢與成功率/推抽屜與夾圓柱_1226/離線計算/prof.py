"""看一條可行路徑各時刻的關節速度、最小淨空、是哪兩個零件最近。"""
import sys
src=open('/tmp/claude-1000/s/234175212920/scratchpad/push/plan.py').read().split("if __name__=='__main__':")[0]
exec(src)
np.set_printoptions(precision=2,suppress=True,linewidth=200)
for To,Tp in((2.8,2.0),(4.0,2.4)):
    for b2 in((0.72,0.0,0.0),(0.72,-0.2,0.0),(0.76,0.1,0.0)):
        r,e=evalp((0.712,-0.034,0.0),b2,True,To=To,Tp=Tp,n=32)
        if r is None: print(To,Tp,b2,'不行',e); continue
        qd=np.diff(r[:,8:],axis=0)/np.diff(r[:,0])[:,None]; tm=(r[1:,0]+r[:-1,0])/2
        k=np.abs(qd).max(1); i=int(k.argmax())
        print('To %.1f Tp %.1f 終點 %s 最快 %.2f 在 %.2f s 第 %d 軸；各軸最快 %s；最小 env %.1f@%.2f self %.1f@%.2f'%(To,Tp,b2,k.max(),tm[i],int(np.abs(qd[i]).argmax())+1,np.abs(qd).max(0),r[:,3].min(),r[int(r[:,3].argmin()),0],r[:,5].min(),r[int(r[:,5].argmin()),0]))
        if To==4.0 and b2[1]==0.0:
            for a in r[::2]: print('   t %.2f p %.3f z %.3f env %.0f 底盤 %.0f 自碰 %.1f σ %.2f 限位 %.2f q %s'%(a[0],a[1],a[2],a[3],a[4],a[5],a[6],a[7],a[8:]))
b=np.r_[o+0.712*pu-0.034*n_,yf]
# 自碰是哪一對
g=M.ik(tcp(0.27,0.0,0.483,True),np.r_[o+0.72*pu,yf]); c=CF.clear_door_fast(np.r_[np.r_[o+0.72*pu,yf],g[0],math.radians(85.0)],M._T_WH0); print('推完姿勢',{k:(round(1e3*float(c[k]),1),c['who'].get(k)) for k in('env','base','self')},np.round(g[0],2))
