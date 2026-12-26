# track.py TAG: hand and car against the push reference (drawer frame: p along pull, x sideways), quick simulation
import sys,json,math,os
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
import drawer_push as DP, door_pick_ctrl as PK, drawer_scene as DS
tag=sys.argv[1]; st=float(sys.argv[2]) if len(sys.argv)>2 else 0.5
w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']
po=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='PUSH_OVER'][0]; pl=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='dr_push'][-1]['app']['plan']
dv=[e for e in ev if e['what']=='pick_dr_pose_vision']
if dv: DS.set_pose(*dv[-1]['pose']) if hasattr(DS,'set_pose') else None
t0=po['t']; i=int(np.argmin(abs(Z[:,0]-t0))); q=Z[i,1:10]
pp=DP.PushPath(PK.K.fk(q,'link_tcp'),q[:3],pl); print('pose used',DS.POSE,'start',np.round([pp.p0,pp.x0,pp.z0],4),po.get('start'),'To,Tp',pp.To,pp.Tp,'b2',pl['b2'])
end=[e['t'] for e in ev if e['what'] in ('pick_stop','pick_dr_closed') and e['t']>t0][0]
for t in np.arange(t0,end+1e-6,st):
    i=int(np.argmin(abs(Z[:,0]-t))); q=Z[i,1:10]; T=PK.K.fk(q,'link_tcp'); a=pp.pxz(T); r=pp.pxz(pp.tcp(t-t0)); b=pp.base(t-t0); th=q[2]
    print('%5.2f hand p/x/z mm %s ref %s | car err fwd/left mm %s yaw %.1f deg (ref yaw move %.1f)'%(t-t0,np.round(np.array(a)*1e3,0),np.round(np.array(r)*1e3,0),np.round(np.array([[math.cos(th),math.sin(th)],[-math.sin(th),math.cos(th)]])@(q[:2]-b[:2])*1e3,0),math.degrees((q[2]-b[2]+math.pi)%(2*math.pi)-math.pi),math.degrees(b[2]-pp.b0[2])), 'u',np.round(Z[i,10:17],2) if Z.shape[1]>16 else '')
