import sys,json,math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, door_close_ctrl as DC
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
cls=[c for c in vars(DC).values() if isinstance(c,type) and '_swing_T' in vars(c)][0]; LIM=DC.P.G.LIM; print('W_LIM %.2f rad/s WA_LIM %.1f rad/s2'%(LIM.W_LIM,LIM.WA_LIM))
import json
for tag in ('pg_B6','pg_A12r'):
    w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; e=[x for x in w['events'] if x['what']=='pick_phase' and x.get('phase')=='SWING'][-1]; q=Z[int(np.argmin(abs(Z[:,0]-e['t']))),1:10]
    ph=math.radians(e.get('phi_deg') or 85.0); o=object.__new__(cls); o.phi_c=ph; o.t_ph0=0.0
    for r in (0.0,1.5,2.0,2.5):
        DC.SWING_RAMP=r; T=o._swing_T(q,DC.PHI_GOAL-ph); o.T_swing=T; t=np.linspace(0,T,2001); f=np.array([o._phi_ref(x) for x in t]); v=np.gradient(f,t); a=np.gradient(v,t); j=np.gradient(a,t)
        print(tag,'phi %.1f ramp %.1f T %.2f s  peak %.3f rad/s acc %.3f jerk %.3f  end %.3f/%.3f deg'%(math.degrees(ph),r,T,abs(v).max(),abs(a).max(),abs(j[20:-20]).max(),math.degrees(f[-1]),math.degrees(DC.PHI_GOAL)),'sw',None if o._sw is None else np.round(o._sw,3).tolist())
