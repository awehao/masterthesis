"""任務甲「擁擠的家」場景檔（格局 A＋6 個方盒；11/28 的 r2w3c 改兩件事）：① 取物區行人的一端縮短，不再穿過方盒；② 難度 2、3 在臥室多一位行人。
車、家具、門、抽屜、起點都不變。行人速度由 D2_WALKER_SPEED_SCALE 給：難度 1＝0.75（現在的）、2＝1.6（最快 0.40 m/s）、3＝2.4（最快 0.60 m/s）。"""
import json, hashlib, numpy as np, os
M='/home/howardchen/masterthesis/'; os.chdir(M)
d=json.load(open('evaluation/experiments/20261128_m8_house_r2w3c_scene.json')); o=json.load(open('evaluation/results/mission/mission_obstacles_m8_house_r2w3c.json'))
L=np.vstack([np.load('evaluation/runs/m8house_d2_unified_%d/log.npz'%r)['L'][::20,1:3] for r in (1021,1025,1033)])
R=[(u['name'],u['x'],u['y'],*u['size'][:2],np.radians(u.get('yaw_deg',0))) for u in o['static_unknown']]+[(f['name'],*f['c'][:2],*f['s'][:2],0.0) for f in d['furniture']+d['walls'] if f['c'][2]-f['s'][2]/2<1.0]
def dist(P,r):
    c,s=np.cos(r[5]),np.sin(r[5]); x=(P[:,0]-r[1])*c+(P[:,1]-r[2])*s; y=-(P[:,0]-r[1])*s+(P[:,1]-r[2])*c
    return np.hypot(np.maximum(abs(x)-r[3]/2,0),np.maximum(abs(y)-r[4]/2,0))
def chk(w):
    t=np.linspace(0,1,400)[:,None]; S=np.array(w['p0'])*(1-t)+np.array(w['p1'])*t; m=min((float(dist(S,r).min()),r[0]) for r in R); e=[float(np.hypot(*(L-np.array(p)).T).min()) for p in (w['p0'],w['p1'])]
    print('  %s 離最近的東西 %.2f m（%s），兩端離路線 %.2f／%.2f m'%(w['name'],m[0],m[1],*e)); return m[0]>=(0.37 if w['name'] in ('walker_l1','walker_l2') else 0.40) and min(e)>=1.2   # l1、l2 是原本就有、沒改的（0.38 m）
W=[dict(w) for w in o['walkers']]; W[3]['p0']=[-2.8,11.4]
n2=dict(name='walker_n2',p0=[-3.9,-2.6],p1=[3.8,-2.6],speed_mps=0.25,dwell_s=1.0,phase_s=14.0,radius=0.25,height=1.7)
for tag,ws,zh in (('hard1',W,'難度 1：6 個方盒、4 位行人'),('hard2',W+[n2],'難度 2、3：6 個方盒、5 位行人')):
    print(zh); assert all([chk(w) for w in ws])
    p='evaluation/results/mission/mission_obstacles_m8_house_%s.json'%tag; json.dump(dict(o,walkers=ws,rule=o['rule']+'；12/30 任務甲（%s）：取物區行人東移 0.6 m 的起點、不再穿過 unknown_c4'%zh),open(p,'w'),ensure_ascii=False,indent=1)
    s=dict(d,name='m8_house_'+tag,created='2026-12-30（Howard：更難的居家任務讓方法有鑑別度）',obstacles=dict(path=p,sha256=hashlib.sha256(open(p,'rb').read()).hexdigest(),n_static_unknown=len(o['static_unknown']),n_walkers=len(ws),walker_speed_mps=0.2))
    json.dump(s,open('evaluation/experiments/20261230_m8_house_%s_scene.json'%tag,'w'),ensure_ascii=False,indent=1)
