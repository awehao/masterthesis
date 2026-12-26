import numpy as np,sys
S='/tmp/claude-1000/s/234175212920/scratchpad/final/eq/'
for x,y in [p.split('=') for p in sys.argv[1:]]:
    a,b=np.load(S+x+'.npz',allow_pickle=True),np.load(S+y+'.npz',allow_pickle=True)
    print(x,'vs',y,{k:(a[k].shape,float(np.abs(np.asarray(a[k],float)-np.asarray(b[k],float)).max()) if a[k].shape==b[k].shape else str(b[k].shape)) for k in ('Z','b0','pth')})
