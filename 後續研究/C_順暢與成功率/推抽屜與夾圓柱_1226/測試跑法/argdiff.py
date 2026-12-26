import re,shlex,sys
s=open('/home/howardchen/masterthesis/evaluation/b_weight/mission_one.sh',encoding='utf-8').read()
def args(g):
    m=re.search(r'^  %s\) ARGS=\((.*?)\);;'%g,s,re.M); d={}
    for x in shlex.split(m.group(1)):
        k,v=x.split('=',1); d[k]=v
    return d
a,b=args(sys.argv[1]),args(sys.argv[2])
for k in b:
    if a.get(k)!=b[k]: print('%-22s %s -> %s'%(k,a.get(k,'(none)'),b[k]))
for k in a:
    if k not in b: print('%-22s %s -> (gone)'%(k,a[k]))
