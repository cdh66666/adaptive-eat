#pragma once
#include <stdint.h>
#include <stdlib.h>
struct Route153 {
 int16_t start,bowl,pull,mouth,rest;
 int lo=0,hi=0; // Taught span plus actual start. All coordinates are raw multi-turn steps.
 uint16_t speed;
 static int delta(int a,int b){return ((b-a+65536+2048)%4096)-2048;}
 bool plan(int now,int r,int b,int m,int pct,int sp){
  if(now<ID1_MULTI_MIN||now>ID1_MULTI_MAX||
     r<ID1_MULTI_MIN||r>ID1_MULTI_MAX||
     b<ID1_MULTI_MIN||b>ID1_MULTI_MAX||
     m<ID1_MULTI_MIN||m>ID1_MULTI_MAX||
     pct<0||pct>100||sp<150||sp>800)return false;
  const int pullPos=b+(m-b)*pct/100;
  if(pullPos<ID1_MULTI_MIN||pullPos>ID1_MULTI_MAX)return false;
  start=now;bowl=b;mouth=m;rest=r;pull=pullPos;speed=sp;
  lo=min(min(now,r),min(b,m));hi=max(max(now,r),max(b,m));
  return true;
 }
 uint32_t deadline(int a,int b,uint32_t original)const{
  uint32_t travel=(1000u*abs(b-a)+speed-1)/speed;
  return original>travel+1500?original:travel+1500;
 }
 bool inside(int pos)const{
  return pos>=ID1_MULTI_MIN&&pos<=ID1_MULTI_MAX&&pos>=lo-80&&pos<=hi+80;
 }
};

// One feed only. Never infer a turn from the requested target or across a gap.
struct Track154 {
 int raw=0,pos=0,phase=-1,count=0,low=0,high=0;
 uint32_t at=0,first=0;
 void reset(int start,uint32_t ms){raw=pos=start;at=ms;count=0;phase=-1;}
 bool fresh(uint32_t ms)const{return ms-at<=150;}
 bool push(int v,uint32_t ms,int speed){
   if(!fresh(ms)||abs(v)>32766)return false;
   int step=v-raw;
   if(abs(step)>2048){
     if(raw<0||raw>4095||v<0||v>4095)return false;
     step=Route153::delta(raw,v);
   }
   if(abs(step)>32+(int)((ms-at)*2u*speed/1000u)||abs(pos+step)>32766)return false;
   pos+=step;raw=v;at=ms;return true;
 }
 void observe(int p,int target,int tol,bool enabled){
   if(p!=phase){phase=p;count=0;}
   if(!enabled||abs(pos-target)>tol){count=0;return;}
   if(!count || pos<high-6 || pos>low+6){first=at;low=high=pos;count=1;return;}
   if(pos<low)low=pos;
   if(pos>high)high=pos;
   if(count<4)++count;
 }
 bool ready(int p,uint32_t ms)const{return p==phase && count>=4 && at-first>=90 && ms-at<=75;}
};
