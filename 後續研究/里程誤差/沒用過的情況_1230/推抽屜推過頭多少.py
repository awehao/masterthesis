import json,numpy as np,sys,glob
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_close_ctrl as D
K=D.K; out=[]
R=[json.loads(l) for l in open('後續研究/里程誤差/沒用過的情況_1230/isaac/isaac.jsonl')]
for r in R:
    d='evaluation/runs/m8house_d2_unified_%d/'%r['run']; j=json.load(open(d+'d2_d2w.json')); rs=json.load(open(d+'result.json')); G=np.array(rs['drawer']['log'],float); L=np.load(d+'log.npz')['L']
    e=[e for e in j['events'] if e['what']=='pick_dr_closed']
    if not e: continue
    tw=e[0]['t']+(0 if 'ctrl_t' in e[0] else 8.01); sg=1 if r['lay']=='B' else -1
    # 手尖往抽屜裡的位置（扣掉抽屜剩的開度）＝推的接觸點離關到底差多少
    m=(L[:,0]>tw-.6)&(L[:,0]<tw+.4); P=[]; 
    for l in L[m][::2]:
        T=K.fk(l[1:10],'link_tcp'); g=G[min(np.searchsorted(G[:,0],l[0]),len(G)-1),1]; P.append((l[0],sg*T[0,3],g))
    P=np.array(P); mv=P[P[:,2]>0.004]; c=np.median(mv[:,1]+mv[:,2])/1 if len(mv) else np.nan   # 接觸時 手x＋開度＝常數
    out.append((round(1000*(P[:,1].max()-c),1),r['lay'],r['seed'],r['verdict'][:4],round(rs['contact_max']['n'],1),round(1000*c)))
for x in sorted(out): print(*x)
