# 把還沒開始的部分改成：26 行定案版（C25，難的先跑）→ 剩下的原本版 → OA；已經開始的行不動。dry run unless --go
import os, sys
O='/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/'; p=O+'工作清單_轉向修正.txt'
L=open(p,encoding='utf-8').read().split('\n'); n=int(open(O+'.next').read())
T=dict(A={1:27.60,2:23.15,3:24.00,4:31.80,5:25.55,6:29.70,7:30.45,8:32.80,9:27.95,10:33.10,11:28.00,12:24.90,13:24.70,14:24.70,15:31.35,16:28.05},
       B={1:28.39,2:30.40,3:34.00,4:27.35,5:25.10,6:34.85,7:25.90,8:23.95,9:26.19,10:22.84})
order=[('B',3),('A',4),('A',6),('A',11),('B',2),('A',10),('B',9),('A',7),('B',4),('A',1),('B',6),('A',13),('B',8),('A',12),('B',5),('A',3),('B',1),('A',16),('B',7),('A',2),('B',10),('A',5),('A',8),('A',9),('A',14),('A',15)]
assert len(order)==26 and len(set(order))==26
new=['%d C25%s D2_WALKER_T0=%.2f'%(s,' LAY=B' if l=='B' else '',T[l][s]) for l,s in order]
head=L[:n]; rest=[x for x in L[n:] if x.strip()]; drop=[x for x in rest if ' C24' in x]; keep=[x for x in rest if ' C24' not in x]
out=head+new+keep
print('next',n,'kept as is',len(head),'new',len(new),'dropped C24',len(drop),'remaining original',keep)
if '--go' in sys.argv:
    t=p+'.tmp'; open(t,'w',encoding='utf-8').write('\n'.join(out)+'\n'); assert int(open(O+'.next').read())==n; os.replace(t,p); print('written',len(out))
