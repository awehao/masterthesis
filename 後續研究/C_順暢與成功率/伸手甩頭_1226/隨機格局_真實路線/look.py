# 看一個格局合爪前後：手的偏差、車的位置（相對站位 b0，沿行進方向 e／垂直）、車速、手臂角度離上下限多近
import json, sys, numpy as np
F='/tmp/claude-1000/s/234175212920/scratchpad/div/first/'; np.set_printoptions(linewidth=250,suppress=True,precision=2)
for a in sys.argv[1:]:
    i,g=a.split(':'); i=int(i); r=[json.loads(l) for l in open(F+g+'.jsonl')]; r=[x for x in r if x['i']==i and x.get('k')==0][0]; Z=np.load(F+'scenes_%s/Z_%d.npz'%(g,i),allow_pickle=True); z=Z['Z']; T=r['t_close']; b=np.array(r['base']); e=np.array(r['e'])
    print(i,g,'站位',b,'行進方向',e,'side',r['side'],'sg',r['sg'],'v',r['v'],'選位關節',np.array(r['q']),'短',r['short'],'合爪',T); n=np.array([-e[1],e[0]])
    for d in np.arange(-1.5,1.3,0.25):
        k=min(np.searchsorted(z[:,0],T+d),len(z)-1); w=z[k]; p=w[4:6]-b[:2]; print('  %5.2f 手 沿 %6.1f 左右 %6.1f 高 %5.1f ｜車 沿 %6.3f 垂直 %6.3f 車頭差 %5.1f ｜速 %s ｜關節 %s'%(d,w[1],w[2],w[3],p@e,p@n,np.degrees((w[6]-b[2]+np.pi)%(2*np.pi)-np.pi),np.round(w[13:16],2),np.round(w[7:13],2)))
