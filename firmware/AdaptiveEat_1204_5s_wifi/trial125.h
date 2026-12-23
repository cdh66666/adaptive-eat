#pragma once
#include <stdint.h>
#include <math.h>
// One slot per condition. Time is unsigned elapsed milliseconds, including pauses.
struct Sample125 { uint32_t ms; int16_t sr,sp,fr,fp; uint8_t phase; };
struct Trial125 {
  uint32_t id,begin,elapsed; int32_t mg; uint16_t n; uint8_t status;
  Sample125 points[680];
  void start(uint32_t key,uint32_t now){id=key;begin=now;elapsed=0;mg=-1;n=0;status=1;}
  void capture(uint32_t now,uint8_t phase,float a,float b,float c,float d,bool force=false){
    elapsed=now-begin;
    if(n && !force && points[n-1].phase==phase && elapsed-points[n-1].ms<200)return;
    if(n<680)points[n++]={elapsed,(int16_t)lroundf(a*10),(int16_t)lroundf(b*10),(int16_t)lroundf(c*10),(int16_t)lroundf(d*10),phase};
  }
};
static Trial125 trials[2];
static int active125=-1;
static uint32_t revision125=0,heartbeat125=0;
static bool weighing125(const char* text,int32_t& out){
  int places=-1,digits=0; int32_t v=0;
  for(;*text;text++){
    if(*text=='.' && places<0 && digits){places=0;continue;}
    if(*text<'0'||*text>'9'||++digits>8||places==3)return false;
    v=v*10+(*text-'0');if(places>=0)places++;
  }
  if(!digits||places==0||v>10000000)return false;
  if(places<0)places=0;
  while(places++<3){if(v>1000000)return false;v*=10;}
  out=v;return true;
}
static void request125();
static void trace125();
static void history125();
static String summary125();
static bool busy125(){
  if(active125<0)return false;
  gWeb.send(409,"text/plain; charset=utf-8","对比测试进行中");return true;
}
