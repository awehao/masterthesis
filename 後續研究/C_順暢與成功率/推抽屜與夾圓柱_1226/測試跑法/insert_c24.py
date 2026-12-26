#!/usr/bin/env python3
# insert_c24.py [--go] : put the C24 lines (2 tests first, then the other 24 situations) right after the line that is running now, ahead of the remaining original runs
import os, sys
O='/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/'; p=O+'工作清單_轉向修正.txt'
A={1:'27.60',2:'23.15',3:'24.00',4:'31.80',5:'25.55',6:'29.70',7:'30.45',8:'32.80',9:'27.95',10:'33.10',11:'28.00',12:'24.90',13:'24.70',14:'24.70',15:'31.35',16:'28.05'}
B={1:'28.39',2:'30.40',3:'34.00',4:'27.35',5:'25.10',6:'34.85',7:'25.90',8:'23.95',9:'26.19',10:'22.84'}
lA=lambda k:'%d C24 D2_WALKER_T0=%s'%(k,A[k]); lB=lambda k:'%d C24 LAY=B D2_WALKER_T0=%s'%(k,B[k])
new=[lA(12),lB(2)]
ra=[k for k in (6,3,11,10,1,2,4,5,7,8,9,13,14,15,16)]; rb=[k for k in (3,8,1,4,5,6,7,9,10)]
i=j=0
while i<len(ra) or j<len(rb):
    for _ in range(2):
        if i<len(ra): new.append(lA(ra[i])); i+=1
    if j<len(rb): new.append(lB(rb[j])); j+=1
assert len(new)==26 and len(set(new))==26
L=open(p,encoding='utf-8').read().rstrip('\n').split('\n'); n=int(open(O+'.next').read())
assert not any(' C24 ' in ' '+l+' ' for l in L), 'already there'
M=L[:n]+new+L[n:]
print('lines',len(L),'->',len(M),'| next index',n,'| running now:',L[n-1],'| then:',M[n:n+3],'... first original after:',M[n+26])
if '--go' in sys.argv:
    open(p+'.tmp','w',encoding='utf-8').write('\n'.join(M)+'\n'); assert int(open(O+'.next').read())==n; os.replace(p+'.tmp',p); print('written')
