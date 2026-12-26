# 手滑進圓柱那段有沒有從旁邊掃到：以合爪後 0.55 秒的手當抓取點，看合爪前 4 秒內「指尖已進到圓柱深度（差 <25 mm）而且左右偏 <45 mm」時的最大左右偏（>10 mm 有推到的風險）
import sys, re, os, json, numpy as np
M='/home/howardchen/masterthesis/'; os.chdir(M+'evaluation'); sys.path[:0]=[M+'evaluation',M+'evaluation/b_weight',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P
K=P.K
for a in sys.argv[1:]:
    if a.isdigit(): f,w=M+'evaluation/runs/m8house_d2_unified_%s/d2_d2w.npz'%a,M+'evaluation/runs/m8house_d2_unified_%s/world.log'%a
    else: f,w=M+'evaluation/results/motm_direct/d2/%s_d2w.npz'%a,M+'evaluation/results/motm_direct/d2/%s.world.log'%a
    try: r=np.load(f,allow_pickle=True)['rows'].astype(float); s=open(w,errors='ignore').read()
    except Exception as e: print(a,'缺',str(e)[:60]); continue
    i=s.find('"what": "pick_start"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',s[i:])
    if i<0 or not m: print(a,'沒有合爪'); continue
    T=float(m.group(1)); t=r[:,0]; fk=lambda k: K.fk(r[k,1:10],'link_tcp')
    G=fk(int(np.searchsorted(t,T+0.55))); z=G[:3,2]; f_=np.cross([0,0,1.0],z); f_/=np.linalg.norm(f_); out=[]
    for k in range(int(np.searchsorted(t,T-4)),int(np.searchsorted(t,T))+1,2):
        d=fk(k)[:3,3]-G[:3,3]; out.append((t[k]-T,-1000*d@z,1000*d@f_,1000*d[2]))
    o=np.array(out); m=(o[:,1]<25)&(np.abs(o[:,2])<45); j=(o[:,1]<25); print('%-9s 進到圓柱深度時左右偏最大 %.1f mm；最後 1 秒 %s'%(a,np.abs(o[m,2]).max() if m.any() else 0,' '.join('%.0f/%.0f'%(x[1],x[2]) for x in o[-51::10])), '｜旁邊經過的時刻', ' '.join('%.1f:%.0f/%.0f'%(x[0],x[1],x[2]) for x in o[j&(np.abs(o[:,2])>=45)][::12]))
