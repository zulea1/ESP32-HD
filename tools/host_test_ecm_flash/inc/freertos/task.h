#pragma once
#include "FreeRTOS.h"
typedef void(*TaskFunction_t)(void*);
int xTaskCreate(TaskFunction_t f,const char*n,int stack,void*arg,int prio,void*h); void vTaskDelete(void*);
