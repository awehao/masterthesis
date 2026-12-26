# 全部成功趟：圓柱、抽屜把手、門把在伸手途中的可見性（實際偵測結果）——機身相機最後一次量到離合爪幾秒、車還要走多遠；手腕相機何時接上；最長空窗
import json, re, sys, math, numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; O=[]
for R in map(int,sys.argv[1:]):
    try: d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)
    except Exception as e: print(R,'缺',str(e)[:50]); continue
    F=d if isinstance(d,list) else d.get('frames',d); m=re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup)
    if not m or '"what": "pick_start"' not in w: continue
    te=float(m.group(1)); i=w.index('"what": "pick_start"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:])
    if not m: continue
    tc=float(m.group(1)); s=np.r_[0,np.cumsum(np.hypot(*np.diff(r[:,1:3],axis=0).T))]; at=lambda t: s[min(np.searchsorted(r[:,0],t),len(s)-1)]
    ob=[(f['t_obs'],f.get('src') or 'wrist',f['cyl'].get('p')) for f in F if f.get('t_obs') is not None and 'cyl' in f and te-1<=f['t_obs']<=tc+0.05]; ok=[x for x in ob if x[2] is not None]
    if not ok: continue
    b=[x for x in ok if x[1]=='base']; wr=[x for x in ok if x[1]!='base']; Pb=np.array([x[2] for x in b]) if b else np.zeros((0,3)); T=[x[0] for x in ok]+[tc]; g=np.diff([te]+T); k=int(np.argmax(g))
    ref=np.median(Pb,0) if len(Pb) else np.median(np.array([x[2] for x in ok]),0); late=[x for x in wr if x[0]>tc-2.5]; lw=np.array([x[2] for x in late])-ref if late else np.zeros((0,3))
    O.append((R,tc-te,at(tc)-at(te),tc-b[-1][0] if b else np.nan,at(tc)-at(b[-1][0]) if b else np.nan,tc-min([x[0] for x in wr if x[0]>(b[-1][0] if b else te)],default=np.nan),g[k],at(([te]+T)[k+1])-at(([te]+T)[k]),1000*Pb.std(0)[:2].max() if len(Pb) else np.nan,len(ok)/max(len(ob),1),1000*np.hypot(*lw[:,:2].mean(0)) if len(lw) else np.nan))
A=np.array(O,float); print('趟數',len(A)); q=lambda j: '%.2f（最差 %.2f）'%(np.nanmedian(A[:,j]),np.nanmax(A[:,j]))
print('只看一次：估計到合爪',q(1),'秒，車走',q(2),'公尺'); print('機身相機最後一次量到：合爪前',q(3),'秒，車還要走',q(4),'公尺；量測散布',q(8),'mm'); print('兩台一起：最長沒看到的空窗',q(6),'秒，那段車走',q(7),'公尺；有量到的影像比例 %.0f%%'%(100*np.nanmean(A[:,9])))
print('手腕相機最後 2.5 秒內有量到的趟數 %d/%d，跟機身相機差'%(np.isfinite(A[:,10]).sum(),len(A)),q(10),'mm'); print('手腕接上時間（合爪前秒）',np.round(np.nanpercentile(A[:,5],[5,50,95]),2))
