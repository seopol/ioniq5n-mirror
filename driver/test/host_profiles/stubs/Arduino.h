#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>
using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using portMUX_TYPE = int;
using esp_err_t = int;
using adc_attenuation_t = int;
constexpr int ADC_11db = 3;
constexpr int pdTRUE = 1, pdFALSE = 0, pdPASS = 1, ESP_OK = 0;
constexpr uint32_t portMAX_DELAY = UINT32_MAX;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define portYIELD_FROM_ISR() ((void)0)
#define pdMS_TO_TICKS(x) (x)
#define IRAM_ATTR
uint32_t millis();
TickType_t xTaskGetTickCount();
void vTaskDelayUntil(TickType_t *, TickType_t);
inline void vTaskDelete(TaskHandle_t) {}
#ifdef HOST_AUTO_NOTIFY_TEST
uint32_t hostAutoTakeNotification();
inline uint32_t ulTaskNotifyTake(int, uint32_t) { return hostAutoTakeNotification(); }
#else
inline uint32_t ulTaskNotifyTake(int, uint32_t) { return 1; }
#endif
inline void vTaskNotifyGiveFromISR(TaskHandle_t, BaseType_t *) {}
inline int xTaskCreatePinnedToCore(void (*)(void *), const char *, uint32_t,
                                  void *, unsigned, TaskHandle_t *handle, int) {
  *handle = reinterpret_cast<void *>(1);
  return pdPASS;
}
struct hw_timer_t {};
inline hw_timer_t *timerBegin(int, int, bool) { static hw_timer_t t; return &t; }
inline void timerWrite(hw_timer_t *, uint64_t) {}
inline void timerAlarmEnable(hw_timer_t *) {}
inline void timerAlarmDisable(hw_timer_t *) {}
inline void timerAttachInterrupt(hw_timer_t *, void (*)(), bool) {}
inline uint64_t mockAlarmIntervalUs = 0;
inline void timerAlarmWrite(hw_timer_t *, uint64_t interval, bool) { mockAlarmIntervalUs = interval; }
inline void timerDetachInterrupt(hw_timer_t *) {}
inline void timerEnd(hw_timer_t *) {}
