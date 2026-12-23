#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include <stdexcept>
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using portMUX_TYPE = int;
using adc_attenuation_t = int;
using TickType_t = uint32_t;
#define pdMS_TO_TICKS(x) (x)
constexpr int ADC_11db = 3, portMUX_INITIALIZER_UNLOCKED = 0;
constexpr int pdTRUE = 1, pdPASS = 1, eSetBits = 1;
constexpr uint32_t portMAX_DELAY = 0xFFFFFFFFU;
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
static int64_t mockNowUs = 1000000;
static unsigned mockAcquires = 0, mockReleases = 0, mockReinits = 0;
static unsigned mockApplied = 0, mockSamples = 0, mockInvalidates = 0, mockFailed = 0;
static bool mockInitOk = true;
struct MockSerial {
  template<class... T> void printf(const char *, T...) {}
  void println(const char *) {}
};
static MockSerial Serial;
inline float temperatureRead() { return 25.0f; }
inline uint32_t millis() { return static_cast<uint32_t>(mockNowUs / 1000); }
inline uint32_t micros() { return static_cast<uint32_t>(mockNowUs); }
inline TickType_t xTaskGetTickCount() { return millis(); }
inline uint32_t ulTaskNotifyTake(int, TickType_t) { return 1; }
inline int xTaskNotifyGive(TaskHandle_t) { return pdTRUE; }
inline void analogReadResolution(uint8_t) {}
inline void analogSetPinAttenuation(uint8_t, adc_attenuation_t) {}
inline uint32_t analogReadMilliVolts(uint8_t) { return 1500; }
inline void delayMicroseconds(uint32_t us) { mockNowUs += us; }
inline int xTaskNotify(TaskHandle_t, uint32_t, int) { return pdTRUE; }
inline int xTaskNotifyWait(uint32_t, uint32_t, uint32_t *, uint32_t) { return pdTRUE; }
inline int xTaskCreatePinnedToCore(void (*)(void *), const char *, uint32_t, void *,
    unsigned, TaskHandle_t *handle, int) { *handle = reinterpret_cast<void *>(1); return pdPASS; }
using esp_err_t = int;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_STATE = 1, ESP_ERR_INVALID_ARG = 2;
