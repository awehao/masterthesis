import sys,json,time,numpy as np
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
import cyl_reach_map as CR
ev=json.load(open('/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_1800/sup.json')); ev=ev if isinstance(ev,list) else ev['events']
gn=np.array([-4.0,10.26]); 
def box(cx,cy,h=.2,n=9):
    e=np.linspace(-h,h,n); return np.vstack([np.c_[cx+e,cy+0*e-h],np.c_[cx+e,cy+0*e+h],np.c_[cx-h+0*e,cy+e],np.c_[cx+h+0*e,cy+e]])
UNK=np.vstack([box(.95,3.0),box(.95,5.4)])
print('D_SIDE',CR.D_SIDE,'LAT',CR.LAT[0],CR.LAT[-1],'LINE_DMIN',CR.LINE_DMIN,'HEAD',CR.HEAD_OFFS,'T_WIN',CR.MOTM_T_WIN,'ENV',CR.SEL_ENV)
def go(c,b,v,unk,g=gn):
    CR.set_scan_pts(unk); t=time.perf_counter(); s=CR.select_motm(np.array(c),np.array(b),v,goal_next=g); return None if s is None else (np.round(s['base'],2).tolist(),round(s['sigma_min'],3),round(s['reach'],2)),round(time.perf_counter()-t,1)
if __name__=='__main__':
    b=[1.09,4.15,.2]
    for c in ([2.0797,4.1458],[2.06,4.10],[2.04,4.14],[2.0,4.14]):
        for nm,u in(('有箱子',UNK),('沒箱子',None)):
            print(c,nm,'v.10',go(c,b,.10,u),'v.06',go(c,b,.06,u),'v.10不限方向',go(c,b,.10,u,None),flush=True)
