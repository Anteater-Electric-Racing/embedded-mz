#pragma once

#include <atomic>
#include <freertos/FreeRTOS.h>


extern std::atomic<TickType_t> adc_last_run_tick;
extern std::atomic<TickType_t> can_last_run_tick;
extern std::atomic<TickType_t> main_last_run_tick;
extern std::atomic<TickType_t> vcu_last_run_tick;

void WDT_Init();
void threadWDT(void *pvParameters);