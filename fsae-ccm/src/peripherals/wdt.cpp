#include <Arduino.h>
#include <esp_err.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>
#include <sdkconfig.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "wdt.h"

#define ADC_FAULT_TIME_THRESHOLD_MS 100
#define CAN_FAULT_TIME_THRESHOLD_MS 100
#define MAIN_FAULT_TIME_THRESHOLD_MS 300
#define VCU_FAULT_TIME_THRESHOLD_MS 1000000

// Global watchdog tick tracking variables
std::atomic<TickType_t> adc_last_run_tick{0};
std::atomic<TickType_t> can_last_run_tick{0};
std::atomic<TickType_t> main_last_run_tick{0};
std::atomic<TickType_t> vcu_last_run_tick{0};

// Bitmask flag definition
static uint8_t WDT_BIT_ADC = 0b0001;
static uint8_t WDT_BIT_CAN = 0b1000;
static uint8_t WDT_BIT_MAIN = 0b0010;
static uint8_t WDT_BIT_VCU = 0b0100;

static uint8_t WDT_REQUIRED_MASK = 0b0000; // 0b000 represents no flags

static constexpr uint32_t WDT_CHECK_PERIOD_MS = 100;

static void WDT_HardwareInit() {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t config = {};
    config.timeout_ms = 1000;
    config.idle_core_mask =
        (1U << CONFIG_FREERTOS_NUMBER_OF_CORES) - 1U;
    config.trigger_panic = true;

    esp_err_t err = esp_task_wdt_init(&config);
    if (err == ESP_ERR_INVALID_STATE) {
        err = esp_task_wdt_reconfigure(&config);
    }
    ESP_ERROR_CHECK(err);
#else
    ESP_ERROR_CHECK(esp_task_wdt_init(1, true));
#endif
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    Serial.println("Watchdog initialized (1 second timeout)");
}

void WDT_Init() {
    TickType_t now = xTaskGetTickCount();
    adc_last_run_tick.store(now, std::memory_order_relaxed);
    can_last_run_tick.store(now, std::memory_order_relaxed);
    main_last_run_tick.store(now, std::memory_order_relaxed);
    vcu_last_run_tick.store(now, std::memory_order_relaxed);
}

void threadWDT(void *pvParameters) {
    WDT_HardwareInit();

    TickType_t now;

    TickType_t adc_ageTicks;
    uint32_t adc_ageMs;

    TickType_t can_ageTicks;
    uint32_t can_ageMs;

    TickType_t main_ageTicks;
    uint32_t main_ageMs;

    TickType_t vcu_ageTicks;
    uint32_t vcu_ageMs;

    uint8_t mask;

    for (;;) {
        const TickType_t adc_last_run =
            adc_last_run_tick.load(std::memory_order_relaxed);
        const TickType_t can_last_run =
            can_last_run_tick.load(std::memory_order_relaxed);
        const TickType_t main_last_run =
            main_last_run_tick.load(std::memory_order_relaxed);
        const TickType_t vcu_last_run =
            vcu_last_run_tick.load(std::memory_order_relaxed);

        now = xTaskGetTickCount();

        adc_ageTicks = now - adc_last_run;
        adc_ageMs = adc_ageTicks * portTICK_PERIOD_MS;

        can_ageTicks = now - can_last_run;
        can_ageMs = can_ageTicks * portTICK_PERIOD_MS;

        main_ageTicks = now - main_last_run;
        main_ageMs = main_ageTicks * portTICK_PERIOD_MS;

        vcu_ageTicks = now - vcu_last_run;
        vcu_ageMs = vcu_ageTicks * portTICK_PERIOD_MS;

        mask = 0b0000;

        if (adc_ageMs >= ADC_FAULT_TIME_THRESHOLD_MS) {
            mask |= WDT_BIT_ADC;
        }
        if (can_ageMs >= CAN_FAULT_TIME_THRESHOLD_MS) {
            mask |= WDT_BIT_CAN;
        }
        if (main_ageMs >= MAIN_FAULT_TIME_THRESHOLD_MS) {
            mask |= WDT_BIT_MAIN;
        }
        if (vcu_ageMs >= VCU_FAULT_TIME_THRESHOLD_MS) {
            mask |= WDT_BIT_VCU;
        }

        // pet if 0b0000
        if (mask == WDT_REQUIRED_MASK) {
            ESP_ERROR_CHECK(esp_task_wdt_reset());
            // Serial.println("WDT fed successfully");
        } else {
            if (mask & WDT_BIT_ADC) {
                Serial.println("WDT: ADC thread overdue");
            }
            if (mask & WDT_BIT_CAN) {
                Serial.println("WDT: CAN thread overdue");
            }
            if (mask & WDT_BIT_MAIN) {
                Serial.println("WDT: Main thread overdue");
            }
            if (mask & WDT_BIT_VCU) {
                Serial.println("WDT: VCU thread overdue");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(WDT_CHECK_PERIOD_MS)); // 100ms delay
    }
}
