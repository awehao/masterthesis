"""Render chapter 4 figures from the audited experiment snapshot; no simulations."""
from pathlib import Path
import json, os
os.environ.setdefault('MPLCONFIGDIR','/tmp/thesis_ch4_mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

HERE=Path(__file__).resolve().parent
D=json.loads((HERE/'data/experiment_snapshot.json').read_text())
OUT=HERE/'figsrc/ch04'
OUT.mkdir(parents=True,exist_ok=True)
font=HERE.parent/'overleaf/fonts/kaiu.ttf'
if font.exists():
    font_manager.fontManager.addfont(font)
    family=font_manager.FontProperties(fname=font).get_name()
else: family='Noto Sans CJK JP'
plt.rcParams.update({'font.family':[family,'DejaVu Sans'],'font.size':14,
 'axes.labelsize':14,'axes.titlesize':14,'xtick.labelsize':12,'ytick.labelsize':12,
 'legend.fontsize':12,'axes.unicode_minus':False,'mathtext.fontset':'stix',
 'pdf.fonttype':42,'svg.fonttype':'path','axes.spines.top':False,
 'axes.spines.right':False,'savefig.facecolor':'white'})
DISPLAY={'M':'移動中操作','S':'停車操作','H':'反應式控制'}
C={'M':'#245b88','S':'#b27926','H':'#a94935'}
manifest=[]
def save(fig,name):
    fig.canvas.draw()
    for ext in ['png','pdf','svg']:
        fig.savefig(OUT/f'{name}.{ext}',dpi=260,bbox_inches='tight',pad_inches=.10)
    plt.close(fig);manifest.append(name)
def tidy(ax):
    ax.grid(axis='y',color='.88',lw=.7);ax.set_axisbelow(True)

regs=['folded','middle','extended'];names=['收合','中間','伸展']
fig,axes=plt.subplots(1,2,figsize=(7.4,3.9),layout='constrained')
models=[('direct','直接積分','#9a9a9a'),('no_bias','設定點模型：偏置為零','#c18746'),('regional_bias','設定點模型：區域偏置',C['M'])]
for ax,metric,title in zip(axes,['mean_mrad','worst_mrad'],['(a) 各軸誤差平均','(b) 最差軸誤差']):
    for j,(key,label,col) in enumerate(models):
        val=[D['m0'][r]['summary'][key][metric] for r in regs]
        ax.bar(np.arange(3)+(j-1)*.25,val,.23,color=col,label=label)
    ax.set_xticks(range(3),names);ax.set_yscale('log');ax.set_ylim(.1,20)
    ax.set_yticks([.1,1,10],['0.1','1','10'])
    ax.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax.set_ylabel('50 ms 預測 RMSE（mrad）');ax.set_title(title);tidy(ax)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,-.01),ncols=1,frameon=False)
save(fig,'m0_prediction_comparison')

fig,axes=plt.subplots(1,2,figsize=(7.4,3.6),layout='constrained')
for i,r in enumerate(regs):
    val=np.array(D['m0_original']['models'][r]['alpha'])
    axes[0].scatter(np.arange(1,7),val,label=names[i],marker=['o','s','^'][i],s=34)
axes[0].axhline(.09501,color='.35',ls='--',lw=1)
axes[0].set(xlabel='關節編號',ylabel='追蹤係數 α',title='(a) 各區域獨立辨識')
axes[0].set_xticks(range(1,7));axes[0].legend(frameon=False);tidy(axes[0])
b=[D['m0'][r]['bias'][1]*1000 for r in regs]
axes[1].bar(names,b,color=[C['M'],'#7b9790',C['S']],width=.58)
axes[1].axhline(0,color='.4',lw=.8)
axes[1].set(ylabel='第二關節偏置（mrad／步）',title='(b) 固定 α 後的區域偏置');tidy(axes[1])
save(fig,'m0_parameters')

methods=['gmpc_scan','mppi','dwb','rpp'];labels=['GMPC','MPPI','DWB','RPP']
fig,axes=plt.subplots(1,2,figsize=(7.4,4),layout='constrained')
base=np.zeros(4)
summ=[D['n1']['summary']['all|'+m] for m in methods]
for vals,label,col in [(np.array([s['clean'] for s in summ]),'無碰撞到達','#3b7a67'),(np.array([s['success']-s['clean'] for s in summ]),'到達但曾碰撞','#d29b50'),(np.array([60-s['success'] for s in summ]),'未到達','#b8bdc2')]:
    axes[0].bar(labels,vals,bottom=base,color=col,label=label,width=.65);base+=vals
axes[0].set(ylabel='路線數（每方法 60 條）',ylim=(0,64),title='(a) 到達與碰撞情形');tidy(axes[0])
for m,l,c in zip(methods,labels,[C['M'],C['H'],C['S'],'#677b69']):
    v=sorted(r['min_clr_m'] for r in D['n1']['runs'] if r['method']==m)
    axes[1].step(v,np.arange(1,len(v)+1)/len(v),where='post',label=l,color=c)
axes[1].axvline(0,color='.4',ls='--',lw=1)
axes[1].set(xlabel='每條路線最小淨空（m）',ylabel='累積比例',title='(b) 最小淨空分布',ylim=(0,1.03));tidy(axes[1])
axes[1].legend(frameon=False,loc='lower right',fontsize=11)
axes[0].legend(loc='upper left',bbox_to_anchor=(0,-.15),frameon=False,fontsize=11)
save(fig,'n1_navigation_comparison')

codes=['A','C','D','E'];nl=['完整','移除\nCBF','移除\n參考調整','僅速度\n調整']
fig,axes=plt.subplots(1,2,figsize=(7.4,3.8),layout='constrained')
for ax,field,scale,ylabel,title in [(axes[0],'min_clr_mean',1000,'平均最小淨空（mm）','(a) 障礙間距'),(axes[1],'shield_ratio_mean',100,'平均防護介入比例（%）','(b) 原始掃描防護介入')]:
    v=[D['n2']['summary']['all|'+c][field]*scale for c in codes]
    ax.bar(nl,v,color=[C['M'],'#a94935','#b27926','#7a8e83'],width=.62)
    ax.set(ylabel=ylabel,title=title,ylim=(0,max(v)*1.27));tidy(ax)
    for i,x in enumerate(v):ax.text(i,x+max(v)*.035,f'{x:.1f}',ha='center',fontsize=12)
save(fig,'n2_navigation_ablation')

wrows=D['w1']['runs'];wok={}
for r in sorted(wrows,key=lambda r:r['run']):
    key=(r['space'],r['strategy'],r['seed'])
    if r['verdict']=='OK' and key not in wok:wok[key]=r
fig,ax=plt.subplots(figsize=(7.4,3.9),layout='constrained')
for i,sp in enumerate(['N','C']):
    for k in range(1,11):
        a,b=[wok[(sp,st,k)]['mission_s'] for st in ['M','S']]
        ax.plot([i*2,i*2+1],[a,b],color='.77',lw=.8,zorder=1)
    for j,st in enumerate(['M','S']):
        v=[wok[(sp,st,k)]['mission_s'] for k in range(1,11)]
        ax.scatter(np.full(10,i*2+j),v,color=C[st],label=DISPLAY[st] if i==0 else None,s=32,zorder=3)
        ax.text(i*2+j,max(v)+3,f'{np.mean(v):.1f} s',ha='center',fontsize=12)
ax.set_xticks([.5,2.5],['一般空間','受限空間']);ax.set(xlim=(-.5,3.5),ylim=(305,405),ylabel='完整任務時間（s）');tidy(ax)
ax.legend(frameon=False,loc='center right')
save(fig,'w1_paired_mission_time')

fig,ax=plt.subplots(figsize=(7.4,3.8),layout='constrained')
ops=list(D['w1']['summary']['N|M']['ops']);short=['開門','圓柱取放','抽屜取筆','關抽屜','回程開關門']
for j,sp in enumerate(['N','C']):
    vals=[np.mean([wok[(sp,'S',k)]['ops'][o]['t']-wok[(sp,'M',k)]['ops'][o]['t'] for k in range(1,11)]) for o in ops]
    ax.bar(np.arange(5)+(j-.5)*.35,vals,.33,color=[C['M'],C['S']][j],label=['一般空間','受限空間'][j])
ax.set_xticks(range(5),short);ax.set_ylabel('平均節省時間（s）');ax.legend(frameon=False);tidy(ax)
save(fig,'w1_stage_time_savings')

conds=['A|N','A|W','B|N','B|W'];xlabels=['格局一\n無行人','格局一\n有行人','格局二\n無行人','格局二\n有行人']
rows=D['e0']['runs'];selected=[r for r in rows if r['run'] in D['e0']['selected_runs']]
fig,ax=plt.subplots(figsize=(7.4,4.5),layout='constrained')
for j,st in enumerate(['M','H','S']):
    for i,key in enumerate(conds):
        lay,tr=key.split('|'); rr=sorted([r for r in selected if r['strategy']==st and r['layout']==lay and r['traffic']==tr],key=lambda r:r['seed'])
        v=[r['mission_s'] for r in rr];offset=(j-1)*.23
        ax.scatter(i+offset+np.linspace(-.035,.035,len(v)),v,color=C[st],s=29,marker={'M':'o','H':'^','S':'s'}[st],label=DISPLAY[st] if i==0 else None,zorder=3)
        ax.hlines(np.mean(v),i+offset-.09,i+offset+.09,color=C[st],lw=2)
ax.set_xticks(range(4),xlabels);ax.set(ylabel='完整任務時間（s）',ylim=(300,446));tidy(ax)
ax.legend(loc='upper left',ncols=3,frameon=False,fontsize=11)
ax.annotate('反應式控制：8 個成功種子',xy=(3,347),xytext=(2.05,316),arrowprops={'arrowstyle':'-','color':'.3'},fontsize=11)
save(fig,'e0_successful_mission_time')

r=D['representative'];t=np.array(r['time']);q=np.array(r['q_a']);xy=np.array(r['base_xy'])
start=next(e['t'] for e in r['events'] if e['what']=='d2_takeover')
use=t>=start;t=t[use]-start;q=q[use];xy=xy[use]
fig=plt.figure(figsize=(7.4,5.4),layout='constrained');gs=fig.add_gridspec(2,2,width_ratios=[1,1.25])
ax=fig.add_subplot(gs[:,0]);ax.plot(xy[:,0],xy[:,1],color=C['M'],lw=1.15)
ax.scatter(xy[0,0],xy[0,1],marker='o',color=C['M'],label='起點');ax.scatter(xy[-1,0],xy[-1,1],marker='x',color=C['H'],label='終點')
ax.set(xlabel='世界座標 x（m）',ylabel='世界座標 y（m）',title='(a) 底盤軌跡');ax.axis('equal');ax.legend(frameon=False,fontsize=11)
av=fig.add_subplot(gs[0,1]);speed=np.linalg.norm(np.gradient(xy,t,axis=0),axis=1)
av.plot(t,speed,color=C['M'],lw=1);av.set(ylabel='底盤速度（m/s）',title='(b) 平移速度');tidy(av)
aq=fig.add_subplot(gs[1,1],sharex=av)
for i in range(6):aq.plot(t,np.degrees(q[:,i]),lw=.9,label=f'q{i+1}')
aq.set(xlabel='任務時間（s）',ylabel='關節角（度）',title='(c) 手臂構型');tidy(aq)
aq.legend(ncols=3,fontsize=10,loc='upper center',bbox_to_anchor=(.5,-.23),frameon=False)
for e in r['events']:
    if e['what'] in ['pass_start','pick_binned','pick_dr_closed','pick_door_closed']:
        for a in [av,aq]:a.axvline(e['t']-start,color='.65',lw=.7,ls='--')
save(fig,'e0_representative_motion')
(HERE/'figure_manifest.json').write_text(json.dumps({'generated_from':'data/experiment_snapshot.json','figures':manifest,'font':family,'printed_width_cm':14.7,'note':'標準繪圖工具依既有紀錄繪製；未重跑模擬。'},ensure_ascii=False,indent=2)+'\n')
print('Generated',len(manifest),'figures')
