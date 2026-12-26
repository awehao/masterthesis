# stand.py <A|B> : clearance of the chosen grasp (car at the chosen place, hand exactly at the cylinder) for all runs of that layout
import sys,os,json,math,glob,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[E+'/motm_b',E,E+'/b_weight']
import door_pick_ctrl as PK; P=PK.P; K=P.K
import door_clear_door_fast as CF
Tw=np.load(E+'/runs/m8house_door_full_2/plan.npz')['T_WH_bind']; Y=sys.argv[1]
R=[json.loads(l) for l in open('/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/isaac.jsonl') if l.strip()]
out=[]
for r in R+[dict(run=k,group='old',lay=None,seed=0,verdict='') for k in range(540,622)]:
    f=E+'/runs/m8house_d2_unified_%d/d2_d2w.json'%r['run']
    if not os.path.exists(f): continue
    ev=json.load(open(f))['events']; a=[e for e in ev if e['what']=='pick_start']; ap=[e for e in ev if e['what']=='pick_app' and 'flow' in e.get('app',{})]
    if not a or not ap: continue
    a=a[0]; ap=[e for e in ap if e['t']<=a['t']][-1]['app']; bg=np.array(a['base_goal'])
    if (bg[0]>0)!=(Y=='A') or 'q_grasp' not in ap['flow']: continue
    q=np.array(ap['flow']['q_grasp']); x=np.r_[bg,q]; T=K.fk(x,'link_tcp'); Tg=np.array(a['T_grasp']); c=CF.clear_door_fast(np.r_[x,math.radians(85)],Tw); x2=x.copy(); 
    d=math.hypot(*(Tg[:2]-bg[:2])); yh=math.atan2(T[1,2],T[0,2]); rel=(yh-bg[2]+math.pi)%(2*math.pi)-math.pi
    out.append((1e3*c['env'],r['run'],r['group'],r.get('seed'),c['who']['env'].split('|')[0],T[2,3]-Tg[2],d,math.degrees(yh),math.degrees(rel),Tg[0],Tg[1],math.degrees(math.atan2(-T[2,0],T[2,1])),str(r.get('verdict'))[:12]))
out.sort(); print(Y,'n',len(out),'中位 %.0f mm'%np.median([o[0] for o in out]))
for o in out[:16]: print('  第 %d 趟 %s 種子 %s：%.0f mm（%s）手比圓柱點高 %+.0f mm｜車到圓柱 %.2f m｜手朝 %.0f°（與車頭差 %.0f°）｜圓柱 %.2f %.2f｜%s'%(o[1],o[2],o[3],o[0],o[4],1e3*o[5],o[6],o[7],o[8],o[9],o[10],o[12]))
v=np.array([o[0] for o in out]); print('  分布',np.percentile(v,[0,10,25,50,75,100]).round(0))
