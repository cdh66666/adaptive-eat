#pragma once
#include "history128.h"
static bool imu125(){return mpuSpoon.online&&mpuForearm.online&&mpuSpoon.initialized&&mpuForearm.initialized&&!gMpuSpoonFails&&!gMpuForearmFails&&isfinite(gSpoonRoll())&&isfinite(gSpoonPitch())&&isfinite(gForearmRoll())&&isfinite(gForearmPitch());}
static void sample125(bool last=false){
  if(active125<0||!imu125())return;
  trials[active125].capture(millis(),active125?8:(gPaused?9:gEatPhaseRaw()),gSpoonRoll(),gSpoonPitch(),gForearmRoll(),gForearmPitch(),last);
}
static void finish125(uint8_t code){
  if(active125<0)return;
  auto &t=trials[active125];sample125(true);t.elapsed=millis()-t.begin;
  t.status=(code==2 && (t.n<2||!imu125()||t.elapsed>=120000))?3:code;
  if(!store128(t,active125))ready128=false;
  active125=-1;++revision125;
}
static void lock125(const char* reason){
  bool running=active125>=0;stopLocked=true;gPaused=false;stopVerified=disarmAll(reason);if(!running)stopSaved=setStopLock(true);
}
static void tick125(){
  if(active125<0)return;
  auto &t=trials[active125];
  if(millis()-t.begin>=120000||t.n>=679||!mpuSpoon.online||!mpuForearm.online||
     (active125==0 && (millis()-heartbeat125>4000||!gArmed||stopLocked||gEatPhase==EAT_IDLE))||
     (active125==1 && (!stopLocked||!stopVerified||!stopSaved||gArmed||gLevelArmed))){
    lock125(millis()-t.begin>=120000?"trial time limit":t.n>=679?"trial sample limit":
      (!mpuSpoon.online||!mpuForearm.online)?"trial imu offline":active125==0&&millis()-heartbeat125>4000?"heartbeat timeout":"comparison interrupted");return;
  }
  sample125();
}
static String summary125(){
  String s=",\"cmp\": ["+String(revision125)+","+String(active125);
  for(auto &t:trials){s+=",["+String(t.id)+","+String(t.status)+","+String(t.status==1?millis()-t.begin:t.elapsed)+","+String(t.mg)+","+String(t.n)+"]";}
  return s+"],\"history\":["+String(count128)+","+String(ready128?1:0)+","+String(limit128)+"]}";
}
static void answer125(int code,const char* msg){gWeb.send(code,"text/plain; charset=utf-8",msg);}
static void request125(){
  String op=gWeb.arg("op"),mode=gWeb.arg("mode");
  if(gWeb.arg("rev")!=String(revision125)|| (mode!="0"&&mode!="1")){answer125(409,"状态已变，请刷新");return;}
  int m=mode=="1";auto &t=trials[m];
  if(op=="pulse" && active125==0 && m==0 && gWeb.arg("id")==String(t.id)){if(millis()-heartbeat125<=4000)heartbeat125=millis();answer125(200,"OK");return;}
  if(op=="end" && m==1 && active125==1){
    tick125();if(active125==1)finish125(2);
    answer125(t.status==2?200:409,t.status==2?"已结束，保持卸力":"记录中断");return;
  }
  if(busy125())return;
  if(op=="save" && !gArmed){
    int i=gWeb.arg("id").toInt();
    if(!ready128||!read128(i)||mode128[i]!=m||archive128.status!=2){answer125(409,"记录不可修改");return;}
    int32_t mg;String w=gWeb.arg("grams");
    if(w.length()!=strlen(w.c_str())||!weighing125(w.c_str(),mg)){answer125(400,"克数最多三位小数，个数填整数，范围 0–10000");return;}
    // Keep existing disk layout: -1 unset, >=0 milligrams, -2-count for 0..10000 pieces.
    String unit=gWeb.arg("unit");
    if(unit.length()!=strlen(unit.c_str()) || (unit!="" && unit!="g" && unit!="pc")){answer125(400,"单位无效");return;}
    if(unit=="pc"){
      if(w.length()>5 || strchr(w.c_str(),'.') || mg%1000){answer125(400,"请填 0–10000 的整数个数");return;}
      mg=-2-mg/1000;
    }
    archive128.mg=mg;
    if(!store128(archive128,m)){answer125(503,"写入失败，请核对历史记录");return;}
    if(t.id==(unsigned)i)t.mg=mg;
    ++revision125;answer125(200,"洒落量已保存");return;
  }
  if(op!="start"||gArmed||gPaused||gEatPhase!=EAT_IDLE||!imu125()||
     (stopLocked&&(!m||!stopVerified||!stopSaved))||(!m&&!gLevelArmed)||
     gWeb.arg("id")!=String(t.id)){
    answer125(409,"请检查暂停、急停、保平及双 MPU 状态");return;
  }
  if(!ready128||count128>=limit128){answer125(409,"存储不可用或已满，未启动");return;}
  uint32_t start=millis();++revision125;
  if(m){
    lock125("manual test");
    if(!stopVerified||!stopSaved){answer125(503,"卸力或锁定未确认，请断电");return;}
  }else{
    startEat();
    if(!gArmed||(gEatPhase!=EAT_TO_BOWL&&gEatPhase!=EAT_TO_REST)){answer125(409,gLastEatErr[0]?gLastEatErr:"动作未启动");return;}
  }
  t.start(count128+1,start);active125=m;heartbeat125=millis();sample125();answer125(200,m?"三轴已卸力，开始手动":"自动测试已开始");
}
static void history125(){
  int id=gWeb.arg("id").toInt();
  if(active125>=0||gArmed||!read128(id)){answer125(409,"暂时无法读取历史记录");return;}
  auto &t=archive128;char b[120];snprintf(b,sizeof b,"[%d,%u,%u,%lu,%ld,%u]",id,(unsigned)mode128[id],(unsigned)t.status,(unsigned long)t.elapsed,(long)t.mg,(unsigned)t.n);
  gWeb.sendHeader("Cache-Control","no-store");gWeb.send(200,"application/json",b);
}
static void trace125(){
  if(busy125())return;
  String mode=gWeb.arg("mode");int id=gWeb.arg("id").toInt();bool hist=gWeb.arg("history")=="1";
  if(gArmed||(hist&&(!read128(id)||mode128[id]!=(mode=="1")))){answer125(409,"无法回读");return;}
  auto &t=hist?archive128:trials[mode=="1"];
  int from=gWeb.arg("from").toInt();
  if((mode!="0"&&mode!="1")||!t.status||gWeb.arg("id")!=String(t.id)||from<0||from>=t.n||gArmed){answer125(409,"记录不可用");return;}
  String body="[";body.reserve(1450);
  for(int i=from;i<t.n&&i<from+30;i++){
    auto &p=t.points[i];char b[76];snprintf(b,sizeof b,"%s[%lu,%d,%d,%d,%d,%u]",i==from?"":",",(unsigned long)p.ms,p.sr,p.sp,p.fr,p.fp,(unsigned)p.phase);body+=b;
  }
  gWeb.sendHeader("Cache-Control","no-store");gWeb.send(200,"application/json",body+"]");
}
