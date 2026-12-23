#pragma once
#include <stddef.h>
#include <stdio.h>
#include <errno.h>
#ifdef ARDUINO
#include <LittleFS.h>
#include <esp_partition.h>
#define HISTROOT "/littlefs/ae128_"
static bool mount128(){
  if(LittleFS.begin(false))return true;
  // Never format on a generic mount error. Only initialize a completely erased data partition.
  const esp_partition_t *p=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_SPIFFS,"spiffs");
  if(!p||p->encrypted||p->size!=0x160000)return false;
  uint8_t buf[512];
  for(size_t off=0;off<p->size;off+=sizeof buf){
    if(esp_partition_read(p,off,buf,sizeof buf)!=ESP_OK)return false;
    for(auto v:buf)if(v!=255)return false;
    if(!(off%32768))delay(1);
  }
  return LittleFS.begin(true);
}
#else
#define HISTROOT "./ae128_"
static bool mount128(){return true;}
#endif
static constexpr unsigned limit128=64;
static Trial125 archive128;
static unsigned count128=0;
static bool ready128=false;
static uint8_t mode128[limit128+1];
static uint32_t crc128(const void* data,size_t n){
  auto b=(const uint8_t*)data;uint32_t crc=~0U;
  while(n--){crc^=*b++;for(int k=0;k<8;k++)crc=(crc>>1)^((crc&1)?0xedb88320U:0);}
  return ~crc;
}
struct Header128{uint32_t magic,bytes,crc;};
static_assert(sizeof(Sample125)==16 && offsetof(Trial125,points)==20,"archive format");
static void path128(char* p,unsigned i){snprintf(p,64,HISTROOT "%02u.bin",i);}
static bool load128(const char* p,unsigned i){
  FILE* f=fopen(p,"rb");if(!f)return false;
  Header128 h{};auto &t=archive128;
  bool ok=fread(&h,1,sizeof h,f)==sizeof h && (h.magic==0x41453100u || h.magic==0x41453101u) && h.bytes>=20 && h.bytes<=sizeof t &&
    fread(&t,1,h.bytes,f)==h.bytes && fgetc(f)==EOF && !ferror(f) && t.id==i && t.n<=680 && h.bytes==20+sizeof(Sample125)*t.n &&
    (t.status==2||t.status==3) && t.mg>=-10002 && t.mg<=10000000 && h.crc==(crc128(&t,h.bytes)^h.magic);
  fclose(f);if(ok)mode128[i]=h.magic&1;return ok;
}
static bool read128(unsigned id){char p[64];path128(p,id);return id>0&&id<=count128&&load128(p,id);}
static bool store128(const Trial125& t,int mode){
  if(!ready128||!t.id||t.id>limit128||t.n>680)return false;
  const unsigned id=t.id;char p[64];path128(p,id);
  const char* tmp=HISTROOT "pending";
  uint32_t bytes=20+sizeof(Sample125)*t.n,tag=0x41453100u+mode;
  Header128 h{tag,bytes,crc128(&t,bytes)^tag};
  FILE *f=fopen(tmp,"wb");if(!f)return false;
  bool ok=fwrite(&h,1,sizeof h,f)==sizeof h && fwrite(&t,1,bytes,f)==bytes && fflush(f)==0;
  if(fclose(f)!=0||!ok||!load128(tmp,id)||rename(tmp,p)!=0||!load128(p,id))return false;
  if(id>count128)count128=id;
  return true;
}
static void init128(){
  count128=0;ready128=false;if(!mount128())return;
  for(unsigned i=1;i<=limit128;i++){
    char path[64];path128(path,i);errno=0;
    FILE* f=fopen(path,"rb");if(!f){if(errno!=ENOENT)return;continue;}fclose(f);
    if(i!=count128+1||!load128(path,i))return;
    trials[mode128[i]]=archive128;count128=i;
  }
  ready128=true;
}
