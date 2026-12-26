"""快速模擬整趟：各段時刻、底盤與手臂 jerk（同 show.py 的算法）、關門後到開走的時間。用法 trip_cmp.py TAG..."""
import json,sys,numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    try: ev=json.load(open(D+tag+'_d2w.json'))['events']; z=np.load(D+tag+'_d2w.npz',allow_pickle=True)
    except Exception as x: print(tag,x); continue
    f=lambda c,k=0:([e['t'] for e in ev if c(e)]+[None]*9)[k]
    t0=f(lambda e:e['what']=='d2_takeover') or z['rows'][0,0]
    M=dict(穿門=f(lambda e:e['what']=='pass_start'),圓柱入盒=f(lambda e:e['what']=='pick_binned'),拉開=f(lambda e:e['what']=='pick_dr_pulled'),筆抬起=f(lambda e:e['what']=='pick_lifted',1),抽屜關好=f(lambda e:e['what']=='pick_dr_closed'),筆入盒=f(lambda e:e['what']=='pick_binned',1),開始關門=f(lambda e:e['what']=='pick_door_close_start'),門關好=f(lambda e:e['what']=='pick_door_closed'),結束=f(lambda e:e['what']=='world_end'))
    r=z['rows']; t=r[:,0]; T=np.arange(t0,M['結束'] or t[-1],0.05); Q=np.stack([np.interp(T,t,r[:,j]) for j in range(1,10)],1); K=np.ones(5)/5; Q=np.stack([np.convolve(Q[:,j],K,'valid') for j in range(9)],1); J=np.diff(Q,3,axis=0)/0.05**3
    st=[(e['what'],e.get('why')) for e in ev if e['what'] in('pick_stop','engineering_abort','abort')]
    print(tag,' '.join('%s %.1f'%(k,v-t0) if v else k+' —' for k,v in M.items()),'| 手臂 jerk %.2f 底盤 %.2f'%(np.sqrt((J[:,3:]**2).sum(1).mean()),np.sqrt((J[:,:2]**2).sum(1).mean())),st)
