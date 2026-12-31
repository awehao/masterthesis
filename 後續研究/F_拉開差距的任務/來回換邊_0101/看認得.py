# 碰前 6 秒內沒被「認得在走」的每一拍：人在盲區嗎？有沒有追蹤？有追蹤但沒判成在走的原因（太新／速度低／淨位移／判成靜物）
import sys,json,math,numpy as np,collections
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import scan_peds as SP, yield_topo as YT
amin,ainc=-3.14159,2*3.14159/359
ALL=collections.Counter(); tot=0
for r in sys.argv[1:]:
    d=M+'evaluation/runs/m8house_d2_unified_%s/'%r; z=np.load(d+'log.npz'); L=z['L']; t=L[:,0]; Sc=np.load(d+'scans.npz')['S']
    G=np.array(json.load(open(d+'result.json'))['walkers']['log'],float); P=G[:,1:].reshape(len(G),-1,2); tg=G[:,0]
    B=np.stack([np.interp(tg,t,L[:,1]),np.interp(tg,t,L[:,2])],1); D=np.hypot(P[:,:,0]-B[:,None,0],P[:,:,1]-B[:,None,1])
    k,n=[(a[0],b[0]) for a,b in [np.where(D<=0.5505)]][0]; tc=tg[k]; sp=SP.ScanPeds(); C=collections.Counter(); line=[]
    for s in Sc[(Sc[:,0]>tc-18)&(Sc[:,0]<=tc)]:
        rg=s[4:].copy(); a=np.degrees(amin+ainc*np.arange(360))%360
        for c in SP.BLIND_C: rg[np.abs((a-c+180)%360-180)<=SP.BLIND_H]=np.inf
        sp.scan(s[0],s[1:4],rg,amin,ainc); sp.step(s[0],s[1:3])
        if s[0]<tc-6: continue
        p=P[np.argmin(abs(tg-s[0])),n]; dd=p-s[1:3]; b=math.degrees(math.atan2(dd[1],dd[0])-s[3])%360; dist=np.hypot(*dd); hw=math.degrees(math.asin(min(.25/dist,1)))
        bz=min(abs((b-c+180)%360-180) for c in SP.BLIND_C); full=bz+hw<=SP.BLIND_H+1; part=bz<SP.BLIND_H+hw
        near=[g for g in sp.G if np.hypot(*(g.x[:2]-p))<.6]; tr=[g for g in sp.trk if np.hypot(*(g.x[:2]-p))<.6]
        if near: c='認得'
        elif not tr: c='沒有追蹤'
        else:
            g=min(tr,key=lambda g:np.hypot(*(g.x[:2]-p))); v=np.hypot(*g.x[2:])
            c='追蹤太新' if s[0]-g.t0<YT.KF_MIN_AGE else '速度低' if v<YT.V_MIN else '淨位移不符' if not g.moving() else '判成靜物' if g.still else '其他'
        c2='全盲' if full else '半盲' if part else '看得到'
        C[(c,c2)]+=1; line.append({'認得':'O','沒有追蹤':'.','追蹤太新':'n','速度低':'s','淨位移不符':'m','判成靜物':'S','其他':'?'}[c] if not full else {'認得':'o'}.get(c,'x'))
    print(r,''.join(line)); ALL.update(C); tot+=sum(C.values())
print('O 認得 o 盲區但還認得 x 全盲沒認得 . 沒有追蹤 n 追蹤太新 s 速度低 m 淨位移不符 S 判成靜物；每格 0.1 秒，最右＝碰到')
for k,v in ALL.most_common(): print(k,'%.1f%%'%(100*v/tot))
