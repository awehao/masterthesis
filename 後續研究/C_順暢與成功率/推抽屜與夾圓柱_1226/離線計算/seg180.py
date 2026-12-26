# pen detection on the same image, upright and turned by 180 deg (the other camera direction)
import sys,os,json,math,time
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
import numpy as np, torch
from PIL import Image
import house_seg as H
R='/home/howardchen/masterthesis/evaluation/'
rows=H.load_rows(R+'house_seg_data/v2,'+R+'house_seg_data/v3b'); meta=json.load(open(R+'house_seg_ckpt/run3/meta.json'))
hold=[r for r in rows if r.get('run') in meta['dev_runs']+meta['test_runs']]
m=H.load_model(R+'house_seg_ckpt/run3/best.pth'); t0=time.time(); res={0:[],180:[]}; n=0
def ax(mk):
    ys,xs=np.where(mk); P=np.c_[xs,ys]-[xs.mean(),ys.mean()]; w,v=np.linalg.eigh(P.T@P); return np.array([xs.mean(),ys.mean()]),math.degrees(math.atan2(v[1,1],v[0,1]))
for r in hold:
    lab=np.asarray(Image.open(os.path.join(r['dir'],r['stem']+'_label.png')),np.uint8); g=lab==5
    if g.sum()<300: continue
    rgb=np.asarray(Image.open(os.path.join(r['dir'],r['stem']+'_rgb.png')).convert('RGB')); n+=1
    for k in (0,180):
        im=rgb if k==0 else rgb[::-1,::-1].copy(); gg=g if k==0 else g[::-1,::-1]
        p=H.predict(m,im,score_t=0.05).get('pen',[])
        if not p: res[k].append((0.0,0.0,np.nan,np.nan)); continue
        q=p[0]; c,a=ax(q['mask']) if q['mask'].sum()>10 else (np.array([np.nan]*2),np.nan); cg,ag=ax(gg)
        res[k].append((q['score'],float((q['mask']&gg).sum())/max(1,float((q['mask']|gg).sum())),float(np.hypot(*(c-cg))),abs((a-ag+90)%180-90)))
    if time.time()-t0>35: break
for k in res:
    a=np.array(res[k]); print(k,'n',len(a),'score>=0.5: %d'%(a[:,0]>=0.5).sum(),'score median %.2f min %.2f'%(np.median(a[:,0]),a[:,0].min()),'IoU median %.2f min %.2f'%(np.median(a[:,1]),a[:,1].min()),'centre px median %.1f p95 %.1f'%(np.nanmedian(a[:,2]),np.nanpercentile(a[:,2],95)),'angle deg median %.1f p95 %.1f'%(np.nanmedian(a[:,3]),np.nanpercentile(a[:,3],95)))
print('s',round(time.time()-t0,1))
