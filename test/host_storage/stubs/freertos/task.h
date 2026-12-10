#pragma once
#include "FreeRTOS.h"
BaseType_t xTaskGetSchedulerState();
TaskHandle_t xTaskGetCurrentTaskHandle();
const char *pcTaskGetName(TaskHandle_t task);
void vTaskDelay(TickType_t ticks);
