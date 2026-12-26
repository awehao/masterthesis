# 里程誤差測試（抽屜把手）：每趟印出看到把手到合爪這段里程偏多少、合爪時手離把手桿中心多遠（前後＝拉的方向、沿桿、上下）、有沒有拉開
import json, os, re, sys, math, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
import door_pass_ctrl as P, drawer_scene as DRS
K=P.K; dt=[float(x) for x in os.environ.get('D2_DRAWER_TRUE','0,0,0').split(',')]; DRS.set_pose(*DRS.offset_pose(*dt)); H0=DRS.handle_T(0.0)[:3,3]; u=np.asarray(DRS.PULL,float); s=np.cross([0,0,1.0],u)
def T(p): c,s_=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s_,p[0]],[s_,c,p[1]],[0,0,1.0]])
for a in sys.argv[1:]:
    try: j=json.load(open(D+a+'_stub.json')); w=open(D+a+'.world.log',errors='ignore').read(); sup=open(D+a+'.sup.log',errors='ignore').read()
    except Exception as e: print(a,'缺',str(e)[:50]); continue
    i=w.find('"what": "pick_dr_start"'); m=re.search(r'"t": ([\d.]+), "n": (\d+), "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]) if i>=0 else None; st=np.load(D+a+'_stub.npz')['rows']
    if not m: print(a,'沒有走到把手合爪；中止：',j.get('abort'), (re.findall(r'"what": "abort[^\n]*',sup) or [''])[-1][:160]); continue
    tc=float(m.group(1)); q=st[np.searchsorted(st[:,0],tc)]; X=K.fk(q[1:10],'link_tcp')[:3,3]; d=1000*(X-H0); lo=j.get('odo'); e=''
    tv=re.search(r'\{"t": ([\d.]+), "what": "dr_handle_vision"',sup); tv=float(tv.group(1)) if tv else tc-8
    if lo and lo['log']:
        L=np.array(lo['log']); rel=lambda t: (lambda r: T(r[4:7])@np.linalg.inv(T(r[1:4])))(L[min(np.searchsorted(L[:,0],t),len(L)-1)])
        p=np.r_[H0[:2],1.0]; pt=np.linalg.inv(rel(tc))@(rel(tv)@p); f=1000*(pt-p)[:2]; e='里程偏 %.1f（前後 %.1f、沿桿 %.1f）mm；'%(np.hypot(*f),f@u[:2],f@s[:2])
    n=len(re.findall(r'"what": "pick_upd", "kind": "drawer"',sup)); r=re.findall(r'"kind": "drawer"[^\n]*?"rej": (\d+)',sup)
    print('%-8s %s合爪時手離把手 前後 %.1f（可接受 −8～+6）、沿桿 %.1f（±15）、上下 %.1f mm；抽屜拉開 %.0f mm；更新事件 %d、擋掉 %s'%(a,e,d@u,d@s,d[2],1000*j['drawer']['q_end'],n,r[-1] if r else '-'))
