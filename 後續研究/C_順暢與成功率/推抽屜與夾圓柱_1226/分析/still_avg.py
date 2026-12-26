import sys, collections, numpy as np
sys.path.insert(0,'/tmp/claude-1000/s/234175212920/scratchpad/still'); import still_list as S
runs=sys.argv[1:]; A=collections.defaultdict(lambda: np.zeros(len(runs))); T=[]
for k,r in enumerate(runs):
    out,tot=S.one(r,False); T.append(tot); seen=collections.Counter()
    # 依先後把每個階段放進任務段
    seg='去程（門把、穿門）'
    for t,p,o,kind,n in out:
        if p=='PULL' or (p=='APPROACH' and o in('observe','marker')) : seg='抽屜（拉開、取筆、放盒、關上）'
        elif t<100: seg='去程到茶几放盒' if t>45 else '去程（門把、穿門）'
        elif t>190: seg='回程關門到終點'
        elif seg.startswith('去程'): seg='抽屜（拉開、取筆、放盒、關上）' if t>100 else seg
        A[seg,p+(':'+o if o else ''),kind][k]+=n
print('趟次',runs,'手動合計',[round(x['手動'],1) for x in T],'都停合計',[round(x['都停'],1) for x in T])
S1=collections.defaultdict(float)
for (s,p,k),v in A.items(): S1[s,k]+=v.mean()
for k,v in S1.items(): print('  ',k,round(v,1))
print()
for (s,p,k),v in sorted(A.items(),key=lambda z:-z[1].mean())[:22]: print('  %-18s %-20s %s 平均 %.1f  %s'%(s,p,k,v.mean(),v.round(1)))
