#pragma once
#include <cstddef>
#include <cstdint>
#include <mutex>
using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using portMUX_TYPE = std::recursive_mutex;
using esp_err_t = int;
using adc_attenuation_t = int;
constexpr int ADC_11db = 3;
constexpr int pdTRUE = 1, pdFALSE = 0, pdPASS = 1, ESP_OK = 0;
constexpr int ESP_FAIL = -1, ESP_ERR_INVALID_STATE = 0x103, ESP_ERR_TIMEOUT = 0x107;
constexpr uint32_t portMAX_DELAY = UINT32_MAX;
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(x) ((x)->lock())
#define portEXIT_CRITICAL(x) ((x)->unlock())
#define pdMS_TO_TICKS(x) (x)
uint32_t millis();
void vTaskDelay(TickType_t);
void vTaskSuspend(TaskHandle_t);
void vTaskDelete(TaskHandle_t);
uint32_t ulTaskNotifyTake(int, TickType_t);
void xTaskNotifyGive(TaskHandle_t);
BaseType_t xTaskCreatePinnedToCore(void (*)(void *), const char *, uint32_t,
                                 void *, UBaseType_t, TaskHandle_t *, BaseType_t);
