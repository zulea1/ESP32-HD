#pragma once
#include "Arduino.h"
#include "freertos/FreeRTOS.h"
#include "driver/twai.h"
struct UdsHandler {
  static void rawCaptureBegin(QueueHandle_t q); static void rawCaptureEnd();
  static bool lockBus(uint32_t){return true;} static void unlockBus(){}
  static bool isTesterPresentEnabled(){return false;} static uint32_t getTesterPresentTarget(){return 0;}
  static void setTesterPresent(bool,uint32_t=0){} static bool isDiagnosticSequenceActive(){return false;} static void setDiagnosticSequenceActive(bool){}
};
