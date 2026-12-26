# 里程誤差測試：每趟印出選位到合爪這段里程偏了多少（控制端看到的位置 vs 真的）、合爪時手離圓柱真值多遠、有沒有夾到、更新了幾次
import json, os, re, sys, math, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
import door_pass_ctrl as P
K=P.K
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
for a in sys.argv[1:]:
    try: j=json.load(open(D+a+'_stub.json')); w=open(D+a+'.world.log',errors='ignore').read()
    except Exception as e: print(a,'缺',str(e)[:50]); continue
    sup=''
    for n in ('.sup.log','.b.log'):
        if os.path.exists(D+a+n): sup=open(D+a+n,errors='ignore').read(); break
    i=w.find('"what": "pick_start"'); m=re.search(r'"t": ([\d.]+), "n": (\d+), "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]) if i>=0 else None
    lo=j.get('odo'); st=np.load(D+a+'_stub.npz')['rows'] if os.path.exists(D+a+'_stub.npz') else None; att=[x for x in j['tail_log'] if x.get('what')=='cyl_attached']
    if not m: print(a,'沒有合爪', '中止' , j.get('stat')); continue
    tc=float(m.group(1)); q=st[np.searchsorted(st[:,0],tc)]; cx=j['cyl']['xy0']; H=K.fk(q[1:10],'link_tcp'); z=H[:2,2]/np.hypot(*H[:2,2]); d=1000*(H[:2,3]-np.array(cx)); lat=d@np.array([-z[1],z[0]]); al=d@z
    e=''
    if lo and lo['log']:
        L=np.array(lo['log']); te=re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup); te=float(te.group(1)) if te else tc-13
        def rel(t):
            r=L[min(np.searchsorted(L[:,0],t),len(L)-1)]; return T(r[4:7])@np.linalg.inv(T(r[1:4]))
        # 在 te 時記住的里程座標位置，到 tc 時指的是真世界的哪裡
        p=np.r_[cx,1.0]; po=rel(te)@p; pt=np.linalg.inv(rel(tc))@po; e='里程偏 %.1f mm；'%(1000*np.hypot(*(pt-p)[:2]))
    n=len(re.findall('"what": "pick_upd",',sup)); en=re.search(r'"what": "pick_upd_end"[^\n]*',sup)
    print('%-8s %s合爪時手離圓柱 左右 %.1f、沿伸手 %.1f mm；%s；更新事件 %d %s'%(a,e,lat,al,'夾到' if att else '沒夾到',n,en.group(0)[:160] if en else ''))
