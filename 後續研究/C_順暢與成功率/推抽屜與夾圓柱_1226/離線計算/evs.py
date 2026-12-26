# evs.py TAG [t0]: events of the drawer part (time since pen approach), stub notes, sup events
import json,sys,os
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
tag=sys.argv[1]
def show(name,evs,keys=None):
    print('---',name)
    for e in evs:
        w=e.get('what') or e.get('event') or ''
        s=json.dumps({k:v for k,v in e.items() if k not in ('t','what')},ensure_ascii=False,default=str)
        if any(x in w or x in s for x in keys): print('%8.2f %-26s %s'%(float(e.get('t') or 0),w,s[:int(os.environ.get('W','330'))]))
w=json.load(open(D+tag+'_d2w.json')) if os.path.exists(D+tag+'_d2w.json') else {}
show('world',w.get('events',[]),['push','PUSH','dr_','LIFT','CARRY','BIN','binned','stowed','stop','abort','tail','HOLD','world_end','observe','marker','dr_push'])
print('aborted',w.get('aborted'))
st=json.load(open(D+tag+'_stub.json')) if os.path.exists(D+tag+'_stub.json') else {}
print({k:(v if len(str(v))<400 else str(v)[:400]) for k,v in st.items() if k in ('abort','drawer','ok','end')})
print([x for x in (st.get('tail_log') or st.get('notes') or []) if 'drawer' in str(x)][:8])
