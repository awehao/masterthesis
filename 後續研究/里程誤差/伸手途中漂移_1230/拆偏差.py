"""合爪時圓柱在夾爪左右方向偏多少，拆成「手沒追到目標」和「目標本身偏」。用法：拆偏差.py <isaac.jsonl…>"""
import json,sys,math,numpy as np
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K=P.K
def T_(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.]])
for f in sys.argv[1:]:
    out=[]
    for l in open(f):
        j=json.loads(l)
        if j['group']!='NM': continue
        d=M+'evaluation/runs/m8house_d2_unified_%d/'%j['run']
        try: ev=json.load(open(d+'d2_d2w.json'))['events']; L=np.load(d+'log.npz')['L']; tr=json.load(open(d+'result.json'))
        except Exception: continue
        c=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE']; g=[e for e in ev if e['what']=='pick_start']
        if not c or not g: continue
        tg=np.array(g[0]['T_grasp'][:3]); xy=(tr.get('cyl') or {}).get('xy0') or tr.get('cyl_xy'); row=[]
        try: lo=np.array(json.load(open(d+'odo.json'))['log'])
        except Exception: lo=None
        for dt in (0.,.3,.6):
            t=c[0]['t']+dt; q=L[min(np.searchsorted(L[:,0],t),len(L)-1),1:10].copy(); T=K.fk(q,'link_tcp'); X=np.eye(3)
            if lo is not None: i=min(np.searchsorted(lo[:,0],t),len(lo)-1); X=T_(lo[i,4:7])@np.linalg.inv(T_(lo[i,1:4])); q[:3]=lo[i,4:7]
            Te=K.fk(q,'link_tcp'); y=Te[:2,1]; tot=1e3*T[:2,1]@(np.array(xy)-T[:2,3]); trk=1e3*y@(tg[:2]-Te[:2,3]); row+= [tot,trk]
        ok=any(e['what']=='cyl_attach_committed' for e in ev); out.append((j['run'],ok,*row,c[0].get('ep_mm') or 0))
    A=np.array([o[2:] for o in out]); print(f.split('/')[-3:-1],len(A)); 
    for k,n in enumerate(('合爪指令','+0.3s','+0.6s')): print('  %s 左右總偏 標準差 %.1f 平均 %.1f｜其中手沒追到目標 標準差 %.1f 平均 %.1f｜剩下（目標本身偏）%.1f'%(n,A[:,2*k].std(),A[:,2*k].mean(),A[:,2*k+1].std(),A[:,2*k+1].mean(),(A[:,2*k]-A[:,2*k+1]).std()))
    print('  合爪指令時 ep_mm 中位 %.1f 最大 %.1f'%(np.median(A[:,-1]),A[:,-1].max())); [print('   沒夾到',o[0],np.round(o[2:],1)) for o in out if not o[1]]
