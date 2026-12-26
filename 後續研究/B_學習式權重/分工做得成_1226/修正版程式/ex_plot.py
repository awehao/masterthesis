import json, numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch
S='/tmp/claude-1000/s/234175212920/scratchpad/div/ex7_'; OUT='/home/howardchen/masterthesis/後續研究/B_學習式權重/分工做得成_1226/例子_同一張桌子兩種夾法.png'
f=next(x.fname for x in fm.fontManager.ttflist if 'Noto Sans CJK' in x.name and 'Regular' in x.fname); plt.rcParams['font.family']=fm.FontProperties(fname=f).get_name(); plt.rcParams['axes.unicode_minus']=False
INK,INK2,BAD,GOOD='#191919','#666666','#dc3c3d','#0a8f1f'; fig,ax=plt.subplots(1,2,figsize=(11,5.4),dpi=130)
for a,k,col,tt,sub in ((ax[0],0,BAD,'× 規則選的夾法：夾不到','車卡在桌角，手還差 40 公分'),(ax[1],3,GOOD,'○ 換個方向開過去：夾到了','車繞過桌角，邊開邊夾')):
    d=np.load(S+'%d.npz'%k,allow_pickle=True); Z=d['Z']; J=json.load(open(S+'%d.npz.json'%k)); c=np.array(J['cx']['cyl']); av=np.array(J['cd']['a']); fv=np.array([-av[1],av[0]]); tx,ty,sx,sy=J['cx']['tab']; P=d['pth']
    j=len(Z)-1 if k==0 else int(np.searchsorted(Z[:,0],J['o']['t_close'])); q=Z[j]; b=q[4:6]; th=q[6]; tcp=c-q[1]/1000*av+q[2]/1000*fv; m=b+0.11*np.array([np.cos(th),np.sin(th)])
    a.add_patch(Rectangle((tx-sx/2,ty-sy/2),sx,sy,fc='#d9d4cc',ec='#a59d90',lw=1.2,zorder=1)); a.text(tx,ty-0.18,'茶几',ha='center',va='center',color=INK,fontsize=13,zorder=2)
    n=int(np.argmin(np.hypot(*(P-Z[0,4:6]).T))) if k==0 else 0; pre=P[:int(np.argmin(np.hypot(*(P-Z[0,4:6]).T)))+1]
    if k==0: a.plot(P[n:n+130,0],P[n:n+130,1],'--',color=INK2,lw=1.6,zorder=2); a.text(-0.55,5.12,'原本要走的路',color=INK2,fontsize=11.5,ha='left',va='bottom')
    tr=np.r_[pre,Z[:j+1:20,4:6],[b]]; a.plot(tr[:,0],tr[:,1],'-',color=col,lw=2.6,zorder=3,solid_capstyle='round')
    i1=int(np.argmin(np.abs(tr[:,0]+2.35))); a.add_patch(FancyArrowPatch(tr[max(i1-6,0)],tr[i1+1],arrowstyle='-|>',mutation_scale=20,color=col,lw=0,zorder=4))
    a.add_patch(Circle(b,0.27,fc='white',ec=col,lw=2.2,zorder=5)); a.text(*b,'車',ha='center',va='center',fontsize=13,color=INK,zorder=8); u=(tcp-m)/np.hypot(*(tcp-m)); p0=b+u*0.27 if k==0 else b+(tcp-b)/np.hypot(*(tcp-b))*0.27
    a.plot([p0[0],tcp[0]],[p0[1],tcp[1]],'-',color=INK,lw=3.4,zorder=6,solid_capstyle='round'); a.plot(*c,'o',ms=11,mfc='#2a6fdb',mec='white',mew=2,zorder=7)
    if k==0: a.annotate('',xy=c,xytext=tcp,arrowprops=dict(arrowstyle='<->',color=INK2,lw=1.3),zorder=6); a.text((c+tcp)[0]/2-0.02,(c+tcp)[1]/2-0.20,'差 40 cm',fontsize=11.5,color=INK,ha='center',va='top',zorder=9,bbox=dict(fc='white',ec='none',alpha=0.8,pad=1))
    a.annotate('圓柱',xy=c+[0.04,-0.02],xytext=(c[0]+0.62,c[1]-0.20),fontsize=12.5,color=INK,ha='left',va='center',arrowprops=dict(arrowstyle='-',color=INK2,lw=1)); a.text((p0[0]+tcp[0])/2+(-0.02 if k==0 else 0.09),(p0[1]+tcp[1])/2+(0.10 if k==0 else 0.02),'手',fontsize=12.5,color=INK,ha='center' if k==0 else 'left')
    a.set_title(tt,fontsize=16,color=INK,pad=26,fontweight='bold'); a.text(0.5,1.015,sub,transform=a.transAxes,ha='center',va='bottom',fontsize=12.5,color=INK2); a.set_xlim(-3.0,0.75); a.set_ylim(3.3,5.65); a.set_aspect('equal'); a.set_xticks([]); a.set_yticks([])
    for s in a.spines.values(): s.set_color('#d0d0d0')
    a.plot([-2.85,-2.35],[3.42,3.42],'-',color=INK2,lw=2); a.text(-2.6,3.47,'50 cm',ha='center',va='bottom',fontsize=10.5,color=INK2)
fig.tight_layout(w_pad=2.5); fig.savefig(OUT,facecolor='white',bbox_inches='tight',pad_inches=0.15); print(OUT)
