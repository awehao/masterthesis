# 完整趟：合爪到確認夾住（CLOSE→LIFT）那段手滑了多少（相對合爪那一刻，沿伸手方向／左右 mm，最大），以及車的速度方向轉了幾度
import sys, re, os, numpy as np
M='/home/howardchen/masterthesis/'; os.chdir(M+'evaluation'); sys.path[:0]=[M+'evaluation',M+'evaluation/b_weight',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P
K=P.K; A=[]
for a in sys.argv[1:]:
    if a.isdigit(): f,w=M+'evaluation/runs/m8house_d2_unified_%s/d2_d2w.npz'%a,M+'evaluation/runs/m8house_d2_unified_%s/world.log'%a
    else: f,w=M+'evaluation/results/motm_direct/d2/%s_d2w.npz'%a,M+'evaluation/results/motm_direct/d2/%s.world.log'%a
    try: r=np.load(f,allow_pickle=True)['rows'].astype(float); s=open(w,errors='ignore').read()
    except Exception as e: print(a,'缺',str(e)[:60]); continue
    i=s.find('"what": "pick_start"'); ph=lambda n: re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "%s"'%n,s[i:]); c,l=ph('CLOSE'),ph('LIFT')
    if i<0 or not c or not l: print(a,'沒有合爪或沒夾到'); continue
    T0,T1=float(c.group(1)),float(l.group(1)); t=r[:,0]; j=np.arange(np.searchsorted(t,T0),np.searchsorted(t,T1)+1,2); H=np.array([K.fk(r[k,1:10],'link_tcp') for k in j]); z=H[0][:3,2]; y=np.cross([0,0,1.0],z); y/=np.linalg.norm(y); d=1000*(H[:,:3,3]-H[0][:3,3])
    dt=np.median(np.diff(t)); n=int(round(0.1/dt)); v=lambda k: (r[k,1:3]-r[k-n,1:3])/0.1; k0,k1=np.searchsorted(t,T0),np.searchsorted(t,T1); v0,v1=v(k0),v(min(k1,len(t)-1)); ang=np.degrees(np.arccos(np.clip(v0@v1/max(np.hypot(*v0)*np.hypot(*v1),1e-9),-1,1)))
    e=(np.abs(d@z).max(),np.abs(d@y).max(),np.hypot(*v0),np.hypot(*v1),ang,T1-T0); A.append(e); print('%-10s 沿伸手 %.1f 左右 %.1f mm；車速 %.2f→%.2f m/s、方向轉 %.0f 度；%.2f s'%((a,)+e))
A=np.array(A); print('平均 沿伸手 %.1f（最差 %.1f） 左右 %.1f（最差 %.1f）'%(A[:,0].mean(),A[:,0].max(),A[:,1].mean(),A[:,1].max()))
