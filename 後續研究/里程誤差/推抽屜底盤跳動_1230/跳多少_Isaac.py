import json,numpy as np
from multiprocessing import Pool
F=['後續研究/里程誤差/沒用過的情況_1230/isaac/isaac.jsonl','後續研究/里程誤差/目標往中間靠_1230/isaac/isaac.jsonl','後續研究/里程誤差/新版整趟_第二輪_1230/isaac/isaac.jsonl','後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl']
def one(a):
    f,r=a; d='evaluation/runs/m8house_d2_unified_%d/'%r['run']
    try:
        j=json.load(open(d+'d2_d2w.json')); e=[e for e in j['events'] if e['what']=='pick_dr_closed'][0]; tc=e.get('ctrl_t',e['t']-8.01)
        if not e.get('pushed'): return None
        z=np.load(d+'d2_d2w.npz',allow_pickle=True); R=[x for x in (json.loads(str(s)) for s in z['log']) if 'n' in x and x.get('phase')=='PUSH' and (x['n']/100-tc)>-1.2]
        U=np.array([x['prop'][:2] for x in R]); L=np.load(d+'log.npz'); cn=L['L'][:,[0,[str(c) for c in L['cols']].index('contact_n')]]; tw=tc+8.01; m=(cn[:,0]>tw-1)&(cn[:,0]<tw+.6)
        dU=np.hypot(*np.diff(U,axis=0).T); return (f.split('/')[-3][:12],r['lay'],r['seed'],r['run'],round(1e3*float(np.hypot(*U.T).max())),round(1e3*float(dU.max())),round(float(cn[m,1].max()),1))
    except Exception as x: return (f.split('/')[-3][:12],r.get('lay'),r['seed'],r['run'],-1,-1,repr(x)[:60])
if __name__=='__main__':
    J=[(f,json.loads(l)) for f in F for l in open(f)]; J=[x for x in J if x[1]['group']=='NM']
    with Pool(2) as p: o=[x for x in p.map(one,J) if x]
    ok=[x for x in o if x[4]>=0]; print(len(ok),'趟有推抽屜；讀不到',len(o)-len(ok))
    for lo,hi in ((0,20),(20,40),(40,80),(80,400)):
        s=[x for x in ok if lo<=x[5]<hi]; print('底盤命令一拍跳 %d–%d mm/s：%d 趟，最大夾力 中位 %.0f 最大 %.0f'%(lo,hi,len(s),np.median([x[6] for x in s]) if s else 0,max([x[6] for x in s]) if s else 0))
    for x in sorted(ok,key=lambda x:-x[5])[:14]: print(*x)
