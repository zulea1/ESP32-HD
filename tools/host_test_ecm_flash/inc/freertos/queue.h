#pragma once
#include "FreeRTOS.h"
QueueHandle_t xQueueCreate(int n,int sz); void vQueueDelete(QueueHandle_t); int xQueueSend(QueueHandle_t,const void*,int); int xQueueReceive(QueueHandle_t,void*,TickType_t);
