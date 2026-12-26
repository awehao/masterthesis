# who.py <run> <A|B> [from s before end] : nearest arm part / object during the reach
import sys,os,json,math,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[E+'/motm_b',E,E+'/b_weight']
import door_pick_ctrl as PK; P=PK.P; K=P.K
import door_clear_door_fast as CF
Tw=np.load(E+'/runs/m8house_door_full_2/plan.npz')['T_WH_bind']
r=int(sys.argv[1]); D=E+'/runs/m8house_d2_unified_%d/'%r; ev=json.load(open(D+'d2_d2w.json'))['events']; L=np.load(D+'log.npz')['L']; t=L[:,0]
a=[e for e in ev if e['what']=='pick_start'][0]; bg=a['base_goal']; Tg=np.array(a['T_grasp']); ab=[e['t'] for e in ev if e['what'] in('engineering_abort',)]; cl=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE']
b=(ab or cl or [t[-1]])[0]; lk=[e['yaw'] for e in ev if e['what']=='pick_yaw_lock'][0]; n=float(sys.argv[2]) if len(sys.argv)>2 else 6.0
print('run',r,'grasp',Tg.round(3),'base goal',np.round(bg,3),'lock',lk,'end',b)
sh,_=P.W._static()
for s in np.arange(max(a['t'],b-n),b+0.011,0.25 if n<8 else 0.5):
    j=min(int(np.searchsorted(t,s)),len(t)-1); x=L[j,1:10]; c=CF.clear_door_fast(np.r_[x,math.radians(85.0)],Tw); T=K.fk(x,'link_tcp'); d=np.hypot(x[0]-bg[0],x[1]-bg[1])
    print(' +%.2f 離站位 %.2f 車 %.3f %.3f %.0f° | 手 %.3f %.3f %.3f 離圓柱 %.0f mm | 環境 %.1f %s 底盤 %.0f 自身 %.0f | u %.2f %.2f %.2f'%(s-a['t'],d,x[0],x[1],math.degrees(x[2]),*T[:3,3],1e3*np.linalg.norm(T[:3,3]-Tg),1e3*c['env'],c.get('who'),1e3*c['base'],1e3*c['self'],*L[j,16:19]))
