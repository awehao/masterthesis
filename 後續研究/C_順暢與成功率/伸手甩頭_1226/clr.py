# clr.py <A|B> <dir>… : smallest arm–environment and base–environment distance until closing (offline trajectories of that layout)
import sys,os,glob,json,math,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[E+'/motm_b',E,E+'/b_weight']
import door_pick_ctrl as PK; P=PK.P; K=P.K
import door_clear_door_fast as CF
Tw=np.load(E+'/runs/m8house_door_full_2/plan.npz')['T_WH_bind']; Y=sys.argv[1]
for d in sys.argv[2:]:
    o=[]
    for f in sorted(glob.glob(d+'/cyl_*_base.npy')):
        r=int(f.split('_')[-2]); ev=json.load(open(E+'/runs/m8house_d2_unified_%d/d2_d2w.json'%r))['events']; a=[e for e in ev if e['what']=='pick_start'][0]; bg=a['base_goal']
        if (bg[0]>0)!=(Y=='A'): continue
        try: T=json.loads(open('%s/%d.txt'%(d,r)).read().strip().splitlines()[-1]).get('T')
        except Exception: T=None
        Z=np.load(f); T=T or Z[-1,0]; Tg=np.array(a['T_grasp']); m=(9e9,0,'',0); mb=9e9; far=9e9
        for z in Z[(Z[:,0]<T)][::10]:
            c=CF.clear_door_fast(np.r_[z[4:13],math.radians(85.0)],Tw); h=np.linalg.norm(K.fk(z[4:13],'link_tcp')[:3,3]-Tg)
            if h>0.13 and c['env']<far: far=c['env']                 # before the hand is at the pre-grasp point
            if c['env']<m[0]: m=(c['env'],z[0],c['who']['env'],h)
            mb=min(mb,c['base'])
        o.append((1e3*m[0],1e3*far,1e3*mb)); print('%-12s %d 手臂最近 %.1f mm（%.1f s，%s，手離圓柱 %.0f mm）｜還沒到圓柱前 %.0f mm｜底盤最近 %.0f mm｜合爪 %s'%(os.path.basename(d),r,1e3*m[0],m[1],m[2],1e3*m[3],1e3*far,1e3*mb,T))
    if o: o=np.array(o); print('%-12s ＝ %s n %d 手臂最近 最小 %.1f 平均 %.1f｜到圓柱前 最小 %.0f 平均 %.0f｜底盤 最小 %.0f'%(os.path.basename(d),Y,len(o),o[:,0].min(),o[:,0].mean(),o[:,1].min(),o[:,1].mean(),o[:,2].min()))
