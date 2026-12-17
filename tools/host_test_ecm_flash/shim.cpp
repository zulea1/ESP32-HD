#include "Arduino.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "uds_handler.h"
#include "can_driver.h"
#include "ecm_flash.h"
#include <thread>
#include <chrono>
SerialClass Serial;
static std::atomic<uint32_t> vt{0};
static std::recursive_mutex cm;
uint32_t millis(){ return vt.load(); }
void delay(uint32_t ms){ vt += ms; }
void h_crit_enter(){ cm.lock(); } void h_crit_exit(){ cm.unlock(); }
struct Q { std::deque<twai_message_t> d; std::mutex m; };
QueueHandle_t xQueueCreate(int,int){ return new Q(); }
void vQueueDelete(QueueHandle_t q){ delete (Q*)q; }
int xQueueSend(QueueHandle_t q,const void*m,int){ Q*p=(Q*)q; std::lock_guard<std::mutex> l(p->m); p->d.push_back(*(const twai_message_t*)m); return 1; }
int xQueueReceive(QueueHandle_t q,void*m,TickType_t t){ Q*p=(Q*)q; std::lock_guard<std::mutex> l(p->m); if(p->d.empty()){ vt+=t; return 0;} *(twai_message_t*)m=p->d.front(); p->d.pop_front(); return 1; }
int xTaskCreate(TaskFunction_t f,const char*,int,void*a,int,void*){ std::thread(f,a).detach(); return 1; }
void vTaskDelete(void*){}
static QueueHandle_t g_cap=nullptr;
void UdsHandler::rawCaptureBegin(QueueHandle_t q){ g_cap=q; } void UdsHandler::rawCaptureEnd(){ g_cap=nullptr; }
static void(*g_tx)(const uint8_t*)=nullptr;
bool CanDriver::transmit(uint32_t,bool,bool,uint8_t,const uint8_t*d){ if(g_tx) g_tx(d); return true; }
extern "C" {
void h_set_tx(void(*cb)(const uint8_t*)){ g_tx=cb; }
void h_push(const uint8_t*f){ if(!g_cap) return; twai_message_t m{}; m.identifier=0x7E8; m.data_length_code=8; memcpy(m.data,f,8); xQueueSend(g_cap,&m,0); }
static uint8_t *obuf; static uint32_t olen;
static bool sink(const uint8_t*d,uint16_t n,void*){ memcpy(obuf+olen,d,n); olen+=n; return true; }
int h_backup(uint8_t*out,char*msg,int mlen){ obuf=out; olen=0; char e[128]=""; if(!EcmFlash::backupPrepare(e,sizeof e)){ snprintf(msg,mlen,"PREP FAIL: %s",e); return -1; }
  EcmFlash::backupStream(sink,nullptr,"TEST DESC | CAL:X",true);
  while(EcmFlash::isRunning()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  EcmFlash::statusJson(msg,mlen); return olen; }
int h_restore(const uint8_t*img,int len,int prelude,char*msg,int mlen){ uint8_t*c=(uint8_t*)malloc(len); memcpy(c,img,len); char e[128]=""; if(!EcmFlash::restoreStart(c,len,prelude,false,e,sizeof e)){ snprintf(msg,mlen,"START FAIL: %s",e); return -1; }
  while(EcmFlash::isRunning()) std::this_thread::sleep_for(std::chrono::milliseconds(2)); EcmFlash::statusJson(msg,mlen); return 0; }
}
