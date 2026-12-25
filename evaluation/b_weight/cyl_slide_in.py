#!/usr/bin/env python3
"""Isaac 完整任務：手往前滑進去夾圓柱時左右偏多少、閉爪前有沒有推動圓柱（12/25）。
用法：D2_YIELD_SIDE=0 /usr/bin/python3 evaluation/b_weight/cyl_slide_in.py 起-迄 輸出.json"""
import json,sys,glob,re,numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
E='/home/howardchen/masterthesis/evaluation/'; R=[]
part=[int(x) for x in sys.argv[1].split('-')]
for n in range(part[0],part[1]+1):
    d=E+'runs/m8house_d2_unified_%d/'%n
    try:
        reg=json.load(open(E+'experiments/20261119_m8_house_d2_unified%d_registration.json'%n)); c=reg['config']; st='H' if 'HOLISTIC=1' in c else 'S' if 'PARK_STRICT=1' in c else 'N' if 'WB_N=' in c else 'M'; lay='B' if 'e0b' in c else 'A'
        ev=json.load(open(d+'d2_d2w.json'))['events']; r=json.load(open(d+'result.json')); G=np.array(r['cyl']['log']); L=np.load(d+'log.npz',allow_pickle=True)['L']
    except Exception as x: continue
    P={}
    for e in ev:
        if e['what'] in('pick_phase','pick_start','pick_line_start'): P.setdefault(e.get('phase') or e['what'],e['t'])
    tc,tl=P.get('CLOSE'),P.get('pick_line_start') or (P.get('CLOSE') or 0)-2.5
    if tc is None: continue
    p0=np.array(r['cyl']['xy0']); mv=np.hypot(*(G[:,1:3]-p0).T); m=G[:,0]<tc+0.05; push=1e3*mv[m].max()
    o=[]
    for t in np.arange(tl-0.5,tc+0.01,0.05):
        i=min(np.searchsorted(L[:,0],t),len(L)-1); T=K.fk(L[i,1:10],'link_tcp'); e=np.linalg.inv(T)@np.r_[p0,0.55,1]; o.append((e[2]*1e3,e[1]*1e3,abs(L[i,18])))
    o=np.array(o); z=o[:,0]; k=np.where(z<=30)[0]
    if not len(k): continue
    j=k[0]; R.append(dict(n=n,st=st,lay=lay,lat30=round(float(o[j,1]),1),w=round(float(o[max(j-10,0):j+1,2].max()),2),push=round(float(push),1),ok=any(e['what']=='pick_lifted' for e in ev)))
open(sys.argv[2],'w').write(json.dumps(R)); print(sys.argv[1],len(R))
