import json,numpy as np,sys
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_close_ctrl as D
K=D.K
R=[json.loads(l) for l in open('後續研究/里程誤差/沒用過的情況_1230/isaac/isaac.jsonl')]
rows=[]
for r in R:
    d='evaluation/runs/m8house_d2_unified_%d/'%r['run']; j=json.load(open(d+'d2_d2w.json')); ev=j['events']; z=np.load(d+'log.npz'); L=z['L']; c=[str(x) for x in z['cols']]; ph=L[:,c.index('phi')]; o=np.array(json.load(open(d+'odo.json'))['log'])
    s=[e['t'] for e in ev if e['what']=='pick_door_close_start']
    if not s: continue
    tc=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='CONFIRM' and e['t']>s[-1]][:1]
    if not tc: continue
    tw=tc[0]   # 控制器時鐘可能差 8 s：兩種都看
    e=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CONFIRM' and e['t']>s[-1]][0]
    if 'ctrl_t' not in e: tw=e['t']+8.01
    i=min(np.searchsorted(L[:,0],tw-0.7),len(L)-1)
    q=L[i,1:10]; T=K.fk(q,'link_tcp')
    TT=json.load(open(d+'truth.json')); Ts=np.array(TT['T_handle_start']); f=ph[i]
    # 門轉 f：把手＝Rz(-f) 繞鉸鏈；用 end 的把手反推（同門角附近）
    Te=np.array(TT['T_handle_end']); 
    hinge=np.array([0.,0.]); a=-(f); Rz=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]])
    Th=np.eye(4); Th[:3,:3]=Rz@Ts[:3,:3]; Th[:3,3]=Rz@Ts[:3,3]
    P=Th[:3,:3].T@(T[:3,3]-Th[:3,3])
    k=np.argmin(abs(o[:,0]-(tw-0.7))); err=o[k,4:6]-o[k,1:3]; errh=Rz.T[:2,:2]@err
    fi=L[min(np.searchsorted(L[:,0],tw+0.3),len(L)-1)][[c.index('finger1'),c.index('finger2')]]
    Rr=Th[:3,:3].T@T[:3,:3]
    rows.append((r['lay'],r['seed'],r['run'],r['verdict'][:6],round(np.degrees(f),1),np.round(1000*P,1).tolist(),np.round(1000*errh,1).tolist(),np.round(1000*fi,2).tolist(),np.round(Rr[:,2],2).tolist(),np.round(Rr[:,1],2).tolist()))
for x in sorted(rows,key=lambda x:x[5][0]): print(*x)
