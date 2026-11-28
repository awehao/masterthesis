#!/usr/bin/env python3
"""Extend the report to 13 pages and audit image/data correspondence.

Read-only with respect to experiments and thesis assets. All new plots come
from saved JSON; no simulation, training, inference, or controller is started.
"""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
import build_m8_method_slides as M

ROOT, OUT, FIG = M.ROOT, M.OUT, M.FIG
DATE='20261128'
CHARTS=OUT/f'核對圖表_{DATE}'
FULL=f'第八次進度報告_本次進度01至13_圖片核對版_{DATE}'
NEW=f'第八次進度報告_新增06至13頁_{DATE}'
DATA=ROOT/'第八次進度報告素材/資料'
METHOD=ROOT/'預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex'
SOURCES={
    'm0':DATA/'M0_手臂模型辨識.json',
    'strict':DATA/'種子批次_移動中vs嚴格停車操作.json',
    'n1':DATA/'N1_導航外部基線_正式結果_r2.json',
    'n2':DATA/'N2_導航消融_結果.json',
    'timing':FIG/'ch04/performance_failure_limit_data.json',
    'residential':FIG/'ch04/residential_task_validation_data.json',
}
EXTRA_INPUTS=[ROOT/'evaluation/runs/m8house_d2_unified_173/log.npz',
              ROOT/'evaluation/runs/m8house_d2_unified_173/result.json',
              ROOT/'evaluation/experiments/20261118_m8_house_r2_scene.json',
              ROOT/'src/my_omnibot_description/config/door_local_v3.yaml']


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read(p):
    return json.loads(Path(p).read_text())


def format_axis(ax):
    ax.spines[['top','right']].set_visible(False)
    ax.grid(axis='y',alpha=.18)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=11)


def export_chart(fig,name,plt):
    fig.savefig(CHARTS/f'{name}.png',dpi=180,facecolor='white',bbox_inches='tight',pad_inches=.10)
    fig.savefig(CHARTS/f'{name}.pdf',facecolor='white',bbox_inches='tight',pad_inches=.10)
    plt.close(fig)
    return CHARTS/f'{name}.png'


def data_charts(plt):
    """Generate task-specific, legible plots rather than shrink four-panel plots."""
    CHARTS.mkdir(exist_ok=True)
    Z={k:read(p) for k,p in SOURCES.items()}
    stats={}
    charts={}
    blue,orange,grey='#236D91','#BA6B38','#8C9BA8'
    z=Z['m0']
    regions=['folded','middle','extended']
    vals={k:[] for k in ['direct','regional','pooled']}
    for region in regions:
        ev=[v for v in z['eval'].values() if v['region']==region and v['split']=='test']
        assert len(ev)==2
        for model in vals:
            key='h50_direct_rms_mrad' if model=='direct' else 'h50_setpoint_rms_mrad'
            rows=[v['regional' if model=='direct' else model][key] for v in ev]
            vals[model].append(float(np.mean(rows)))
    stats['m0']={'statistic':'Mean of 2 test-segment x 6-axis RMSE values, 50 ms open-loop',
                  'regions':regions,'models':vals,'note':'Regional parameters fitted on train; offline prediction, not online-control ablation.'}
    fig,ax=plt.subplots(figsize=(7.6,4.5))
    xx=np.arange(3)
    for j,(key,label,color) in enumerate([('direct','直接速度積分',grey),('regional','各構型分區模型',blue),('pooled','三區合併模型',orange)]):
        x=xx+(j-1)*.24
        ax.bar(x,vals[key],.22,label=label,color=color)
        for x0,y in zip(x,vals[key]):ax.text(x0,y+.10,f'{y:.2f}',ha='center',fontsize=10)
    ax.set_xticks(xx,['收合','中間','伸展'])
    ax.set_ylabel('50 ms 預測 RMSE（mrad）',fontsize=12)
    ax.set_ylim(0,8.1)
    ax.set_title('測試段六軸 RMSE 的平均',fontsize=14,pad=10)
    ax.legend(frameon=False,fontsize=10,ncol=1,loc='upper left')
    format_axis(ax)
    fig.tight_layout()
    charts['m0']=export_chart(fig,'M0_三構型測試段預測',plt)

    z=Z['strict'];rows=z['runs']
    paired={}
    for walk in [0,1]:
        means={}
        seeds=sorted(set(r['seed'] for r in rows if r['mode']=='M' and r['walk']==walk and r['verdict']=='OK') &
                     set(r['seed'] for r in rows if r['mode']=='S' and r['walk']==walk and r['verdict']=='OK'))
        assert len(seeds)==8
        for mode in ['M','S']:
            means[mode]=[float(np.mean([r['mission_s'] for r in rows if r['mode']==mode and r['walk']==walk and r['seed']==s and r['verdict']=='OK'])) for s in seeds]
        diff=np.array(means['M'])-means['S']
        paired[walk]={'seeds':seeds,'M':means['M'],'S':means['S'],'M_mean':float(np.mean(means['M'])),
                      'S_mean':float(np.mean(means['S'])),'diff':diff.tolist(),'difference_mean':float(diff.mean()),
                      'negative':int((diff<0).sum()),'positive':int((diff>0).sum())}
        assert abs(diff.mean()-z['summary'][f'M_minus_S_w{walk}']['mean'])<.06
    stats['strict']={'paired':paired,'timing':'world_end - d2_takeover, simulated seconds',
                     'selection':'Successful cases only; repeated successes averaged within seed and mode, then seeds equally weighted.',
                     'scope':'Development versions differ; strict parking is a sequence strategy with whole-body motion allowed during contact.'}
    fig,axs=plt.subplots(1,2,figsize=(11.8,3.6),gridspec_kw={'width_ratios':[1,1.25]})
    for j,(mode,label,color) in enumerate([('M','移動中',blue),('S','嚴格停車',orange)]):
        y=[paired[w][f'{mode}_mean'] for w in [0,1]]
        x=np.arange(2)+(j-.5)*.32
        axs[0].bar(x,y,.30,label=label,color=color)
        for a,b in zip(x,y):axs[0].text(a,b+6,f'{b:.1f}',ha='center',fontsize=11)
    axs[0].set_xticks([0,1],['無行人','有行人'])
    axs[0].set_ylim(0,470)
    axs[0].set_ylabel('交權至返回時間（模擬 s）',fontsize=12)
    axs[0].set_title('成功配對種子的平均時間',fontsize=14)
    axs[0].legend(frameon=False,fontsize=11,loc='upper left',ncol=2)
    for w,label,color,marker in [(0,'無行人，8 對',blue,'o'),(1,'有行人，8 對',orange,'s')]:
        axs[1].plot(paired[w]['seeds'],paired[w]['diff'],marker=marker,lw=1.5,color=color,label=label)
    axs[1].axhline(0,color='#333333',lw=.8,ls='--')
    axs[1].set_xticks(range(2,10))
    axs[1].set_xlabel('茶几圓柱位置種子',fontsize=12)
    axs[1].set_ylabel('移動中 − 嚴格停車（s）',fontsize=12)
    axs[1].set_ylim(-75,22)
    axs[1].set_title('每個種子的成對時間差',fontsize=14)
    axs[1].legend(frameon=False,fontsize=10,loc='upper center',ncol=2)
    for ax in axs:format_axis(ax)
    fig.tight_layout(w_pad=2.2)
    charts['strict']=export_chart(fig,'住宅_嚴格停車成功配對',plt)

    z=Z['n1']; methods=['gmpc_scan','mppi','dwb','rpp'];labels=['GMPC','MPPI','DWB','RPP']
    summary=z['summary']
    for m in methods:
        r=[r for r in z['runs'] if r['method']==m]
        assert len(r)==60 and sum(v['success'] for v in r)==summary[f'all|{m}']['success']
        assert sum(v['clean'] for v in r)==summary[f'all|{m}']['clean']
    stats['n1']={m:summary[f'all|{m}'] for m in methods}
    fig,axs=plt.subplots(1,2,figsize=(11.8,3.6),gridspec_kw={'width_ratios':[1.35,1]})
    x=np.arange(4)
    for dx,key,label,color in [(-.17,'success','到達',grey),(.17,'clean','零碰撞到達',blue)]:
        y=[summary[f'all|{m}'][key] for m in methods]
        axs[0].bar(x+dx,y,.32,color=color,label=label)
        for a,b in zip(x+dx,y):axs[0].text(a,b+.8,str(b),ha='center',fontsize=11)
    axs[0].set_ylim(0,70);axs[0].set_xticks(x,labels)
    axs[0].set_ylabel('趟數（各 60 條路線）',fontsize=12)
    axs[0].set_title('到達與零碰撞到達（幾何判定）',fontsize=13)
    axs[0].legend(frameon=False,ncol=2,fontsize=10,loc='upper right')
    y=[summary[f'all|{m}']['time_mean'] for m in methods]
    axs[1].bar(x,y,color=[blue,grey,grey,grey],width=.60)
    for a,b in zip(x,y):axs[1].text(a,b+2,f'{b:.1f}',ha='center',fontsize=11)
    axs[1].set_xticks(x,labels);axs[1].set_ylim(0,135)
    axs[1].set_ylabel('模擬時間（s）',fontsize=12)
    axs[1].set_title('各組到達趟的平均時間',fontsize=13)
    for ax in axs:format_axis(ax)
    fig.tight_layout(w_pad=2.2)
    charts['n1']=export_chart(fig,'N1_r2_到達與時間',plt)

    z=Z['n2'];ss=z['summary'];cfg=['A','B','C','D','E']
    labs=['A\n完整','B\n無障礙速度','C\n無 CBF','D\n無參考調整','E\n僅調速']
    for c in cfg:
        rs=[r for r in z['runs'] if r['method']==('gmpc_scan' if c=='A' else c)]
        assert len(rs)==20 and sum(r['clean'] for r in rs)==ss[f'all|{c}']['clean']
    stats['n2']={c:ss[f'all|{c}'] for c in cfg}
    fig,axs=plt.subplots(1,2,figsize=(11.8,3.6))
    colors=[blue,grey,orange,orange,grey]
    y=[ss[f'all|{c}']['clean'] for c in cfg]
    axs[0].bar(range(5),y,color=colors,width=.60)
    for a,b in enumerate(y):axs[0].text(a,b+.25,f'{b}/20',ha='center',fontsize=11)
    axs[0].set_ylim(0,23);axs[0].set_ylabel('趟數',fontsize=12)
    axs[0].set_title('零碰撞到達（幾何判定）',fontsize=14)
    y=[ss[f'all|{c}']['shield_ratio_mean']*100 for c in cfg]
    axs[1].bar(range(5),y,color=colors,width=.60)
    for a,b in enumerate(y):axs[1].text(a,b+.6,f'{b:.1f}%',ha='center',fontsize=11)
    axs[1].set_ylim(0,49);axs[1].set_ylabel('改動命令的拍數比例（%）',fontsize=12)
    axs[1].set_title('共用 Shield 的介入比例',fontsize=14)
    for ax in axs:
        ax.set_xticks(range(5),labs);format_axis(ax)
    fig.tight_layout(w_pad=2.2)
    charts['n2']=export_chart(fig,'N2_消融與防護介入',plt)

    timing=Z['timing']['timing'];stages=timing['stages'];order=['grasp','open','pass','pick']
    fig,ax=plt.subplots(figsize=(7.2,4.4))
    y=np.arange(4)
    for d,key,label,col in [(-.17,'p50','中位數',blue),(.17,'p95','第95百分位',orange)]:
        v=[stages[s]['roundtrip_ms'][key] for s in order]
        ax.barh(y+d,v,.30,color=col,label=label)
        for yy,vv in zip(y+d,v):ax.text(vv+.6,yy,f'{vv:.1f}',va='center',fontsize=11)
    ax.axvline(50,color='#444444',ls='--',lw=1)
    ax.text(50.6,.98,'50 ms',transform=ax.get_xaxis_transform(),fontsize=10,ha='left',va='top')
    ax.set_yticks(y,['初段導航與抓持','開門','穿門及導航','取放與回程'])
    ax.invert_yaxis();ax.set_xlim(0,68)
    ax.set_xlabel('派工至回覆的主機耗時（ms）',fontsize=12)
    ax.set_title('第173趟，各階段來回耗時',fontsize=14)
    ax.legend(frameon=False,fontsize=10,loc='lower right')
    format_axis(ax);ax.grid(axis='x',alpha=.18);ax.grid(axis='y',visible=False)
    fig.tight_layout()
    charts['timing']=export_chart(fig,'第173趟_控制來回耗時',plt)
    stats['timing']={'responses':timing['response_count'],'above_50ms':sum(v['n_above_50ms'] for v in stages.values()),
                      'max_roundtrip_ms':max(v['roundtrip_ms']['max'] for v in stages.values()),
                      'real_time_factor':timing['real_time_factor'],'opening_p95_ms':stages['open']['roundtrip_ms']['p95']}
    # Redraw only the trajectory panel to keep room/axis labels readable.
    # The base map is schematic; it does not show time-varying obstacles.
    import yaml
    from matplotlib.patches import Rectangle
    log=np.load(EXTRA_INPUTS[0]);L=log['L'];cols={str(x):i for i,x in enumerate(log['cols'])}
    result=read(EXTRA_INPUTS[1]);reg=read(EXTRA_INPUTS[2])
    door=yaml.safe_load(EXTRA_INPUTS[3].read_text())
    fig,ax=plt.subplots(figsize=(6.5,3.9))
    def footprint(item,color):
        c,s=item['c'],item['s']
        ax.add_patch(Rectangle((c[1]-s[1]/2,-c[0]-s[0]/2),s[1],s[0],fc=color,ec='#78818A',lw=.5))
    for item in reg['walls']:footprint(item,'#535E68')
    for item in reg['furniture']:footprint(item,'#E1E5E8')
    lo,hi=door['wall']['extent_x'];gap=door['frame_clear_width'];th=door['wall']['thickness']
    for a,b in [(lo,-door['wall'].get('hinge_side_recess',0.)),(gap,hi)]:
        footprint({'c':[(a+b)/2,th/2,0],'s':[b-a,th,0]},'#535E68')
    dp=result['drawer']['pose_true']
    ax.add_patch(Rectangle((dp[1]-.2875,-dp[0]-.15),.575,.30,fc='#A5B9C5',ec='#263545',lw=.6))
    mission=Z['residential']['mission'];t=L[:,cols['t']]
    mask=(t>=mission['takeover_sim_s'])&(t<=mission['world_end_sim_s']+1e-5)
    route=L[mask][::10]
    ax.plot(route[:,2],-route[:,1],color=blue,lw=1.25)
    origin=L[np.argmin(abs(t-mission['takeover_sim_s'])),1:3]
    ax.plot(origin[1],-origin[0],'o',mfc='white',mec=blue,ms=6)
    for label,xy in [('起終點',(-4.3,-2.8)),('通行門',(-1.,1.3)),('茶几',(4.5,-3.4)),('抽屜',(10.,3.4))]:
        ax.text(*xy,label,ha='center',fontsize=11,bbox={'facecolor':'white','edgecolor':'none','alpha':.9,'pad':1})
    ax.set_aspect('equal');ax.set_xlim(-7.4,13.);ax.set_ylim(-5.5,5.5)
    ax.set_xlabel('世界座標 y（m）',fontsize=11);ax.set_ylabel('負世界座標 x（m）',fontsize=11)
    ax.set_title('第173趟底盤軌跡與靜態配置底圖',fontsize=13)
    ax.spines[['top','right']].set_visible(False);ax.tick_params(labelsize=10)
    fig.tight_layout()
    charts['trajectory']=export_chart(fig,'第173趟_住宅靜態底圖與軌跡',plt)
    stats['residential_trajectory']={'run':173,'timing_s':mission['duration_s'],
                                      'coordinates':['world_y','-world_x'],
                                      'base_map':'registered static scene; dynamic walkers, unknown obstacles, and door poses not drawn'}
    return Z,stats,charts


def replace_text(slide,old,new):
    from xml.sax.saxutils import escape
    count=0
    for i,part in enumerate(slide.parts):
        if escape(old) in part:
            slide.parts[i]=part.replace(escape(old),escape(new));count+=1
    for i,item in enumerate(slide.drawing):
        if item[0]=='text' and old in item[5]:
            a=list(item);a[5]=a[5].replace(old,new);slide.drawing[i]=tuple(a)
    assert count>=1,(slide.number,old)


def make_pages(charts):
    # Revise page 02's conceptual sequence only in this dated review edition.
    early=M.make_slides()
    s2=early[0]
    replace_text(s2,'RGB 實例分割','分割與深度配對')
    replace_text(s2,'深度與幾何估測','時間與座標對齊')
    replace_text(s2,'觀測時間對齊','操作幾何估測')
    replace_text(s2,'模擬分割示例與選位示意','測試集分割與選位示意')
    for s in early:s.stem+=f'_{DATE}核對版'
    S=M.Slide
    navy,blue=M.NAVY,M.BLUE
    s6=S(6,'本次進度（六）全身模型與命令執行',
         '沿用全身 GMPC 核心，將手臂追蹤動態與底盤運動放入共同預測',
         f'本次進度06_全身模型與命令執行_{DATE}',
         '圖片：預口試第三章原理示意｜底盤與手臂聯合求解；不同任務的末端耦合與啟用限制有所不同')
    s6.text(.50,1.55,7.15,.32,'手臂命令先累積成設定點，再由實際關節追蹤',15.6,navy,True)
    s6.image(FIG/'ch03/arm_setpoint_tracking.png',.50,2.08,7.13,3.80,
             '手臂設定點追蹤的原理示意；不是本次辨識曲線。')
    s6.card(7.96,1.59,4.90,1.34,'01','預測狀態：15 維',
            '底盤位姿 3 維＋實際關節 6 維\n再加入手臂位置設定點 6 維')
    s6.card(7.96,3.09,4.90,1.34,'02','共同輸入：9 維',
            '底盤速度修正 3 維\n手臂設定點變化率 6 維')
    s6.card(7.96,4.59,4.90,1.34,'03','成本與限制共同求解',
            '兼顧路徑、末端與命令變化\n檢查關節、設定點及輪級限制')
    s6.banner('設定點已改變，不代表實際關節已到達；預測需保留兩者差異')

    s7=S(7,'本次進度（七）命令延遲與偏置補償',
         '將預測起點對齊命令生效時刻，並依量測殘差修正模型與接近目標',
         f'本次進度07_命令延遲與偏置補償_{DATE}',
         '時間軸為方法示意｜偏置與末端補償依階段啟用；個別線上效益仍待相同版本消融驗證')
    s7.image(FIG/'ch03/command_execution_timeline.png',.50,1.72,7.03,4.45,
             '既定命令、生效時刻、接受新控制段及逾時停止尾段之方法示意。')
    s7.card(7.89,1.59,4.97,1.34,'01','前推至命令生效時刻',
            '依在途命令與限制前推狀態\n參考也從相同生效時間起算')
    s7.card(7.89,3.09,4.97,1.34,'02','區分兩種補償',
            '模型偏置修正狀態預測\n有界 TCP 積分修正接近目標')
    s7.card(7.89,4.59,4.97,1.34,'03','承接與停穩分別判定',
            '候選須通過期限及幾何核對\n實際停穩另看速度與保持時間')
    s7.banner('預測、QP 與停止檢查共用一致模型，承接實際已放行的命令')

    s8=S(8,'本次進度（八）三種構型的模型預測驗證',
         '新增收合、中間與伸展構型的獨立激勵，檢查設定點模型的跨構型表現',
         f'本次進度08_三構型模型預測驗證_{DATE}',
         'M0：Isaac 無負載；每區2段測試、各6軸，50 ms開迴路；分區參數由train估計，非線上控制消融')
    s8.image(charts['m0'],.49,1.70,7.38,4.47,
             'M0：由六段獨立test資料的六軸50ms預測RMSE重畫；分區及合併參數僅由train辨識。')
    s8.card(8.10,1.59,4.76,1.34,'01','與住宅任務同一命令鏈',
            '物理步 10 ms、控制 20 Hz\n位置設定點積分與延遲鏈一致',12.8)
    s8.card(8.10,3.09,4.76,1.34,'02','分區模型降低預測誤差',
            '直接積分平均約 5.36–6.45 mrad\n分區模型約 0.19–0.28 mrad',12.8)
    s8.card(8.10,4.59,4.76,1.34,'03','偏差具有構型差異',
            '三區跟隨係數接近 0.095\n合併偏差仍留下較大殘差',12.8)
    s8.banner('此結果支持執行模型的描述能力，線上補償的獨立貢獻另需驗證')

    s9=S(9,'本次進度（九）同一趟住宅任務的整合紀錄',
         '以同一趟的實際底盤軌跡、任務事件及相機影格，核對觀測與動作串接',
         f'本次進度09_住宅任務整合紀錄_{DATE}',
         '第173趟代表案例 n=1｜不同時刻RGB觀測；抓持含FixedJoint簡化；RTF 0.613，非即時或可靠性估計')
    s9.text(.51,1.57,5.50,.31,'實際底盤軌跡與住宅靜態底圖',16,navy,True)
    s9.text(6.88,1.57,5.94,.31,'同趟不同時刻的 RGB 觀測',16,navy,True)
    s9.image(charts['trajectory'],.50,2.00,5.94,3.86,
             '由第173趟log.npz重畫實際底盤軌跡，疊於登錄靜態底圖；未繪逐時行人、未知障礙與門扇姿態。')
    s9.text(.65,5.94,5.64,.30,'底圖未繪逐時行人、未知障礙與門扇姿態',11,M.MUTED)
    s9.image(FIG/'ch04/residential_visual_observations.png',6.87,2.00,5.98,4.20,
             '第173趟在46.99、111.19、164.79、189.59模擬秒的原始RGB；非同步四視角或遮罩效果。')
    s9.banner('開門、圓柱收納、抽屜取筆與返回：控制交權至結束共 335.3 模擬秒')

    s10=S(10,'本次進度（十）移動中與嚴格停車策略比較',
          '無行人及有行人各8個成功配對種子，時間從控制交權計至返回結束',
          f'本次進度10_移動中與嚴格停車比較_{DATE}',
          '僅成功配對、種子等權平均；版本不一、FixedJoint、模擬時間；兩組接觸段均允許全身協同')
    s10.image(charts['strict'],.49,1.71,12.36,3.70,
              'r3嚴格停車比較：同種子同組先平均；無行人8對全較快，有行人6對較快2對較慢；跨開發版本。')
    s10.text(.65,5.55,12.05,.32,'嚴格停車：底盤到站停穩才展臂，手臂停穩才開車；開門與拉推抽屜仍共用全身控制。',13.3)
    s10.text(.65,6.02,12.05,.32,'有行人的時間差也受抵達時刻影響；目前不能把完成數當成同版本可靠性比較。',13.3)
    s10.banner('本批平均減少：無行人 58.4 秒（15.5%）；有行人 34.8 秒（9.0%）',6.54)

    s11=S(11,'本次進度（十一）導航方法的外部基線比較',
          'N1 r2：Gazebo三種布局、每方法60條共同路線，共240趟有效紀錄',
          f'本次進度11_導航外部基線比較_{DATE}',
          '15條依GMPC首輪未達結果調整難度後四方法重跑；非盲測；同Shield及0.26m/s，行人用幾何判定碰撞')
    s11.image(charts['n1'],.49,1.76,12.36,3.80,
              'N1 r2開發後情境：58/60到達、52/60零判定碰撞到達；15條按GMPC首輪未達調整後四方法重跑。')
    s11.text(.65,5.65,12.03,.33,'本研究 GMPC 在此批到達數與零碰撞到達數較高，仍有 7 趟出現判定碰撞。',13.4)
    s11.text(.65,6.10,12.03,.33,'時間只統計各組到達趟，分母不同；DWB／RPP 的共同成功配對通常較快。',13.4)
    s11.banner('到達與淨空表現需連同時間、繞路及情境選擇方式一起解讀',6.56)

    s12=S(12,'本次進度（十二）導航模組的消融比較',
          'N2：20條共同路線，完整配置沿用N1結果，其餘四種配置各新增20趟',
          f'本次進度12_導航消融比較_{DATE}',
          '各配置20路線，皆保留Shield；事件數少、連續指標p值未校正多重比較；結果限此Gazebo條件')
    s12.image(charts['n2'],.49,1.76,12.36,3.80,
              'N2固定20條路線，A沿用N1相同路線；完整組18/20零碰撞到達，無障礙速度組19/20。')
    s12.text(.65,5.68,12.03,.32,'移除 CBF 或參考調整時，平均 Shield 介入較多；這是共用防護下的條件結果。',13.4)
    s12.text(.65,6.12,12.03,.32,'此批尚未辨識障礙速度預測與側移的額外效益，完整配置也未在所有指標最佳。',13.4)
    s12.banner('依實際消融結果界定各模組的作用，保留未觀察到改善的結果',6.56)

    s13=S(13,'本次進度（十三）計算耗時與停止核對',
          '以第173趟代表案例說明完整控制回覆耗時，並區分命令停止與實際停穩',
          f'本次進度13_計算耗時與停止核對_{DATE}',
          '第173趟舊版代表案例；50 ms為一倍速20 Hz對照，實際採降低配速；整段RTF與任務事件計時範圍不同')
    s13.image(charts['timing'],.49,1.78,7.40,4.28,
              '第173趟6688筆完整來回耗時：58筆超過50ms，最大60.22ms；實際配速下結果，非實時認證。')
    s13.card(8.10,1.59,4.76,1.34,'01','完整回覆耗時有長尾',
             '6688 筆中 58 筆超過 50 ms\n最大值 60.22 ms',12.8)
    s13.card(8.10,3.09,4.76,1.34,'02','模擬配速仍低於一倍速',
             '371.56 模擬秒／606.0 主機秒\n平均實時因子約 0.613',12.8)
    s13.card(8.10,4.59,4.76,1.34,'03','停止需回看實際運動',
             '命令歸零、管線排清後\n另核對底盤及關節速度保持窗',12.8)
    s13.banner('求解成功、回覆準時、軌跡可行與實際停穩，分別核對')
    return early,[s6,s7,s8,s9,s10,s11,s12,s13]


def audit(slides,before):
    """Produce a human-readable CSV plus exact hashes for each displayed asset."""
    rows=[]
    method_scope={
        2:('測試集與方法示意','符合；僅支持分割與選位流程','改正頁面資料流程為時間座標對齊後再估測操作幾何；不把測試集圖說成線上同趟。'),
        3:('設計曲線','符合但限規則示例','保留非實測標示；0.06m/s、0.55均非本次性能結論。'),
        4:('候選運動示意','符合方法；效益須看消融','不由側移示意推論其必然有效；第12頁呈現N2未辨識額外效益。'),
        5:('URDF構型與機構示意','符合關節式物件協同操作','區分示意與實錄；固定抓持是運動學前提，無摩擦力學保證。'),
        6:('手臂位置介面示意','符合增廣模型原理','標示為沿用核心及原理示意；單關節圖不當成完整控制驗證。'),
        7:('命令執行時間軸','符合第三章3.7流程','偏置更新與TCP積分分工，未把全部階段視為同時啟用。'),
        8:('11/28 M0 測試資料圖','符合且資料條件明確','各區train估參數、test評估；不宣稱線上補償或帶負載泛化。'),
        9:('第173趟觀測與事件紀錄','符合代表案例，非批次可靠性','四格為同趟不同時刻RGB；非分割輸出、非同步；n=1與理想抓持已標。'),
        10:('r3 嚴格停車開發比較','符合；限成功配對與跨版本資料','使用M對S，不沿用舊M對P的18.3秒；接觸段保留全身控制且揭露時機效應。'),
        11:('11/28 N1 r2','符合；揭露情境後選調整','15條依GMPC首輪未達選出調整，非盲測；不宣稱普遍安全最佳或零碰撞。'),
        12:('11/28 N2 消融','符合；保留未見效益結果','20路線、A取自N1、Shield共用；B與E未辨識額外效益，完整組並非全指標最佳。'),
        13:('第173趟耗時資料','符合歷史案例；不代表最新全部版本','完整來回非單純QP耗時；降配速且RTF0.613；50ms為對照而非通過期限證明。'),
    }
    rows.append({'頁次':'01','圖片':str((FIG/'ch02/simulation_environment_map.png').relative_to(ROOT)),
                 '類型':'住宅靜態配置示意','核對結果':'符合整體研究場景，非逐趟實測配置',
                 '處置與界線':'與住宅門、茶几、抽屜位置對應；不含逐趟未知障礙、行人或軌跡；沿用原總覽頁。',
                 'sha256':digest(FIG/'ch02/simulation_environment_map.png')})
    for s in slides:
        kind,status,action=method_scope[s.number]
        for img in s.images:
            p=img['path']
            rows.append({'頁次':str(s.number),'圖片':str(p.relative_to(ROOT)),'類型':kind,
                         '核對結果':status,'處置與界線':action+' '+img['description'],'sha256':digest(p)})
    for p,why in [
        (FIG/'ch04/navigation_method_comparison.png','較早導航比較，不是11/28 N1 r2四方法60路線；不作本次新批次圖。'),
        (FIG/'ch04/cbf_scan_shield_ablation.png','較早CBF與Shield批次，不等於本次N2五配置20路線。'),
        (FIG/'ch04/residential_strategy_seed_comparison.png','舊停車P非嚴格停車S；不可支持新版嚴格停車58.4秒結果。'),
        (FIG/'ch04/arm_model_prediction_validation.png','較早辨識資料，不作11/28 M0三構型獨立測試的證據。'),
    ]:
        rows.append({'頁次':'不採用','圖片':str(p.relative_to(ROOT)),'類型':'早期結果圖',
                     '核對結果':'與本次新批次不一致','處置與界線':why+' 原檔保留。','sha256':digest(p)})
    path=OUT/f'本次進度01至13_圖片符合性核對_{DATE}.csv'
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=['頁次','圖片','類型','核對結果','處置與界線','sha256'])
        wr.writeheader();wr.writerows(rows)
    manifest={'date':'2026-11-28','research_title':'動態環境下移動機械臂之預測導航與關節式物件協同操作',
              'scope':'Image-to-claim, source version, data basis, visual legibility, and evidence scope; not new physical validation.',
              'method_source':str(METHOD.relative_to(ROOT)),'method_sha256':digest(METHOD),
              'data_sources':{k:{'path':str(p.relative_to(ROOT)),'sha256':before[str(p)]} for k,p in SOURCES.items()},
              'trajectory_inputs':[{'path':str(p.relative_to(ROOT)),'sha256':before[str(p)]} for p in EXTRA_INPUTS],
              'audit':rows,'checks':{'source_assets_unchanged':True,'editable_deck_structure':'validated',
                                     'preview_renderer':'matplotlib; shares geometry and text with native PPTX',
                                     'powerpoint_application_rendered':False}}
    (OUT/f'本次進度01至13_來源與核對_{DATE}.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    return path


def main():
    OUT.mkdir(exist_ok=True)
    # Hash input figures and data before producing outputs.
    asset_paths=list((FIG/'ch02').glob('*.png'))+list((FIG/'ch03').glob('*.png'))+list((FIG/'ch04').glob('*.png'))
    asset_paths+=list(SOURCES.values())+EXTRA_INPUTS+[METHOD]
    before={str(p):digest(p) for p in asset_paths}
    plt=M.setup_rendering()
    _,stats,charts=data_charts(plt)
    early,new=make_pages(charts)
    from matplotlib.backends.backend_pdf import PdfPages
    temp=OUT/f'本次進度02至13_{DATE}.pdf'
    with PdfPages(temp) as pdf:
        for s in early+new:M.render_slide(s,plt,pdf)
    with PdfPages(OUT/f'{NEW}.pdf') as pdf:
        for s in new:
            # Read saved page as a visual in the added-only PDF; the combined PDF keeps vector pages above.
            fig=plt.figure(figsize=(40/3,7.5),dpi=144)
            ax=fig.add_axes([0,0,1,1]);ax.imshow(plt.imread(OUT/f'{s.stem}.png'));ax.axis('off')
            pdf.savefig(fig);plt.close(fig)
    M.write_deck(early+new,FULL,include_intro=True)
    M.write_deck(new,NEW)
    M.validate_deck(OUT/f'{FULL}.pptx',13)
    M.validate_deck(OUT/f'{NEW}.pptx',8)
    subprocess.run(['pdfunite',str(M.INTRO.with_suffix('.pdf')),str(temp),str(OUT/f'{FULL}.pdf')],check=True)
    for group,name in [(new[:4],'新增06至09頁'),(new[4:],'新增10至13頁')]:
        fig,axes=plt.subplots(2,2,figsize=(40/3,7.5),dpi=144)
        fig.subplots_adjust(left=0,right=1,bottom=0,top=1,wspace=.02,hspace=.02)
        for ax,s in zip(axes.flat,group):ax.imshow(plt.imread(OUT/f'{s.stem}.png'));ax.axis('off')
        fig.savefig(OUT/f'{name}_預覽_{DATE}.png',dpi=144,facecolor='#E6EBEF');plt.close(fig)
    for p in asset_paths:assert digest(p)==before[str(p)],f'Input changed during build: {p}'
    report=audit(early+new,before)
    (OUT/f'本次進度_數據核對_{DATE}.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2))
    with ZipFile(OUT/f'本次進度01至13_逐頁圖片與核對_{DATE}.zip','w',ZIP_DEFLATED) as z:
        z.write(M.INTRO.with_suffix('.png'),M.INTRO.with_suffix('.png').name)
        for s in early+new:z.write(OUT/f'{s.stem}.png',f'{s.stem}.png')
        z.write(report,report.name)
        z.write(OUT/f'本次進度01至13_來源與核對_{DATE}.json',f'本次進度01至13_來源與核對_{DATE}.json')
    print(json.dumps({'new_pages':8,'total_pages':13,'audit_csv':str(report),'input_files_unchanged':len(asset_paths),
                      'full_deck':str(OUT/f'{FULL}.pptx')},ensure_ascii=False))


if __name__=='__main__':
    main()
