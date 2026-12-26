# 回程關門轉門段：底盤離門扇的淨空（mm），用「真的底盤」與「控制端估計的底盤」各算一次；門檻 100 mm
import json,sys,os,math,numpy as np
R='/home/howardchen/masterthesis/evaluation'; D=R+'/results/motm_direct/d2/'
sys.path[:0]=[R+'/motm_dry',R,R+'/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir(R)
sys.argv,A=[sys.argv[0]],sys.argv[1:]
import door_wbopt as WB, door_clear_door_fast as CF
import door_pass_ctrl as P
W=P.W; print('門檻',W.THR)
for a in A:
    try: st=np.load(D+a+'_stub.npz')['rows']; w=open(D+a+'.world.log',errors='ignore').read().splitlines(); J=json.load(open(D+a+'_d2w.json')); T0=np.array(J['T_true'])
    except Exception as e: print(a,'缺',str(e)[:80]); continue
    ev=[]
    for l in w:
        if l.startswith('[d2w] {'):
            try: ev.append(json.loads(l[6:]))
            except ValueError: pass
    i0=next((i for i,e in enumerate(ev) if e.get('what')=='door_bind2_ack'),None)
    if i0 is None: print(a,'沒抓到回程門把'); continue
    t0=ev[i0]['t']; t1=next((e['t'] for e in ev[i0:] if e.get('phase') in ('UNBIND','FINGERS','RETREAT') or e.get('what') in ('tail_started','engineering_abort','world_end')),st[-1,0])
    M=st[(st[:,0]>=t0)&(st[:,0]<=t1)][::25]
    try: O=np.array(json.load(open(D+a+'_stub.json'))['odo']['log'])
    except Exception: O=None
    tr,es,ef,sb,sf=[],[],[],[],[]; K=P.K; ref=None
    for r in M:
        q=r[1:10]; phi=r[10]; tr.append(1000*CF.clear_door_fast(np.r_[q,phi],T0)['base'])
        if O is not None:
            o=O[min(np.searchsorted(O[:,0],r[0]),len(O)-1)]; qe=np.r_[o[4:7],q[3:]]; c=CF.clear_door_fast(np.r_[qe,phi],T0); es.append(1000*c['base']); sb.append(1000*c['shell_bar'])
            h=K.fk(qe,'link_tcp')[:2,3]; an=math.atan2(h[1],h[0]); ref=ref or (an,phi); ph=ref[1]-((an-ref[0]+math.pi)%(2*math.pi)-math.pi); c=CF.clear_door_fast(np.r_[qe,ph],T0); ef.append(1000*c['base']); sf.append(1000*c['shell_bar']); dphi=math.degrees(ph-phi); mx=max(abs(dphi),globals().get('mx',0) if len(ef)>1 else 0)
    f=lambda x:' '.join('%.0f'%v for v in x[::4])
    print('%-8s %.1f–%.1f s 真的 最小 %.1f：%s'%(a,t0,t1,min(tr),f(tr)))
    if es: print('%19s估計 最小 %.1f：%s'%('',min(es),f(es)))
    if es: print('%19s門角由手算 底盤最小 %.1f：%s；殼–桿 最小 估計 %.1f → 由手算 %.1f（%.1f–%.1f）；門角差最大 %.2f 度'%('',min(ef),f(ef),min(sb),min(sf),min(sf),max(sf),mx))
