// 每個核心一條執行緒，每 1 ms 醒一次；醒晚了超過 TH ms 就記下時間與核心（看是整台一起停還是單一核心排隊）
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
static double TH=12, TEND; static FILE*f; static pthread_mutex_t mu=PTHREAD_MUTEX_INITIALIZER;
static double now(clockid_t c){struct timespec t;clock_gettime(c,&t);return t.tv_sec+t.tv_nsec*1e-9;}
static void*run(void*a){int c=(int)(long)a;cpu_set_t s;CPU_ZERO(&s);CPU_SET(c,&s);pthread_setaffinity_np(pthread_self(),sizeof s,&s);
 struct timespec d={0,1000000};char path[64];double l=now(CLOCK_MONOTONIC);
 while(l<TEND){nanosleep(&d,0);double n=now(CLOCK_MONOTONIC);if((n-l)*1e3>TH){unsigned long long x=0,y=0,z=0;FILE*g=fopen("/proc/thread-self/schedstat","r");if(g){if(fscanf(g,"%llu %llu %llu",&x,&y,&z)<0)x=0;fclose(g);}
   pthread_mutex_lock(&mu);fprintf(f,"%.4f %.4f cpu%d gap %.1f rq %.1f\n",l,n,c,(n-l)*1e3,y/1e6);fflush(f);pthread_mutex_unlock(&mu);n=now(CLOCK_MONOTONIC);}l=n;}return 0;}
int main(int c,char**v){f=fopen(v[1],"a");TEND=now(CLOCK_MONOTONIC)+atof(v[2]);TH=atof(v[3]);pthread_t t[16];for(long i=0;i<16;i++)pthread_create(t+i,0,run,(void*)i);for(int i=0;i<16;i++)pthread_join(t[i],0);}
