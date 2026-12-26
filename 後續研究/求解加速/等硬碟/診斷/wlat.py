import os,time,numpy as np
f=[os.open('/tmp/claude-1000/s/088362368120/scratchpad/ot/wlat.log',os.O_CREAT|os.O_WRONLY|os.O_APPEND),os.open('/dev/shm/wlat.log',os.O_CREAT|os.O_WRONLY|os.O_APPEND)]
s=b'x'*160+b'\n'; R=[[],[]]; te=time.time()+75; k=0
while time.time()<te:
    for i in (0,1) if k%2 else (1,0):
        c=time.thread_time(); a=time.perf_counter(); os.write(f[i],s); b=time.perf_counter(); R[i].append(((b-a)*1e3,(time.thread_time()-c)*1e3))
    k+=1; time.sleep(0.005)
for n,r in zip(('硬碟','記憶體'),R):
    a=np.array(r); j=np.argsort(-a[:,0])[:6]; print(n,len(a),'次；中位 %.4f ms；>10 ms %d 次；最慢'%(np.median(a[:,0]),(a[:,0]>10).sum()),[(round(x,1),round(c,2)) for x,c in a[j]])
