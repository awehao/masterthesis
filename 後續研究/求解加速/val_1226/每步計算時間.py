# 每一步的計算時間（送出狀態到收到命令）分階段統計：即時要 ≤50 ms；晚到連續幾步
import json, sys, os, collections, numpy as np
M='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/d2_d2w.npz'
R=[int(x) for x in sys.argv[2:]]; G=collections.defaultdict(list); ST=collections.defaultdict(list); per=[]
NM=dict(grasp='門把：靠近、抓',open='開門',**{'pass':'穿門'}); 
def name(e):
    m=e.get('mode'); p=e.get('phase') or '-'
    return (NM.get(m,m)+'｜'+p) if m in('pick','pass') else NM.get(m,str(m))
for r in R:
    try: L=np.load(M%r,allow_pickle=True)['log']
    except Exception as x: print(r,'缺',str(x)[:50]); continue
    prev=None; run=0; late=0; n=0; mxs=0
    for s in L:
        e=json.loads(str(s)); t=e.get('roundtrip_ms')
        if t is None: continue
        k=name(e); G[k].append(t); n+=1
        if t>50: late+=1; run+=1; mxs=max(mxs,run)
        else:
            if run: ST[prev].append(run)
            run=0
        prev=k
    per.append((r,n,late,mxs))
print('趟數',len(per),'每趟步數中位',int(np.median([p[1] for p in per])),'每趟晚到步數 中位',int(np.median([p[2] for p in per])),'最多',max(p[2] for p in per),'最長連續晚到',max(p[3] for p in per))
print('%-34s %7s %6s %6s %6s %7s %8s %s'%('階段','步數/趟','中位','95%','99%','最大','>50ms %','連續晚到最長'))
for k in sorted(G,key=lambda k:-sum(np.array(G[k])>50)):
    a=np.array(G[k]); print('%-34s %7.0f %6.1f %6.1f %6.1f %7.1f %7.2f%% %s'%(k,len(a)/len(per),*np.percentile(a,(50,95,99)),a.max(),100*(a>50).mean(),max(ST[k]) if ST[k] else 0))
    if sys.argv[1]!='all' and len(a) and (a>50).sum()==0 and (a>40).sum()==0: pass
