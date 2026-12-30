import json,numpy as np,glob,os
for f in sorted(glob.glob('evaluation/results/motm_direct/d2/*_d2w.npz'),key=os.path.getmtime)[-60:]:
    t=os.path.basename(f)[:-8]
    try:
        R=[x for x in (json.loads(str(s)) for s in np.load(f,allow_pickle=True)['log']) if 'n' in x and x.get('phase')=='PUSH']
        if len(R)<5: continue
        U=np.array([x['prop'][:2] for x in R]); d=1e3*np.hypot(*np.diff(U,axis=0).T); k=int(d.argmax())
        if d.max()>20: print(t,'最大跳 %.0f mm/s，離推完 %.2f s'%(d.max(),(R[-1]['n']-R[k+1]['n'])/100))
        else: print(t,'%.0f'%d.max(),end=' ')
    except Exception as e: pass
