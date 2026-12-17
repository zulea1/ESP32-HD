#pragma once
#include "../Arduino.h"
typedef void* QueueHandle_t; typedef uint32_t TickType_t; typedef int BaseType_t; typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) h_crit_enter()
#define portEXIT_CRITICAL(x) h_crit_exit()
#define pdMS_TO_TICKS(x) (x)
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
void h_crit_enter(); void h_crit_exit();
