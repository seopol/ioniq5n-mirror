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
constexpr int ADC_11db = 3, portMUX_INITIALIZER_UNLOCKED = 0;
constexpr int pdTRUE = 1, pdPASS = 1, eSetBits = 1;
constexpr uint32_t portMAX_DELAY = 0xFFFFFFFFU;
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
static int64_t mockNowUs = 1000000;
static int mockSide = 0;
static int64_t mockClockOffset[2] = {0, 200000};
static uint32_t mockEvents[2] = {0, 0};
static int mockWakeRefs[2] = {0, 0};
static void (*mockOnRelease)(int) = nullptr;
static unsigned mockAcquires = 0, mockReleases = 0, mockReinits = 0;
static unsigned mockApplied = 0, mockSamples = 0, mockInvalidates = 0, mockFailed = 0;
static bool mockInitOk = true;
struct MockSerial {
  void begin(unsigned) {}
  int available() { return 0; }
  int read() { return -1; }
  template<class... T> void printf(const char *, T...) {}
  void println(const char *) {}
};
static MockSerial Serial;
inline float temperatureRead() { return 25.0f; }
inline uint32_t millis() { return static_cast<uint32_t>((mockNowUs + mockClockOffset[mockSide]) / 1000); }
inline int xTaskNotify(TaskHandle_t handle, uint32_t bits, int) {
  mockEvents[reinterpret_cast<uintptr_t>(handle) - 1] |= bits; return pdTRUE;
}
inline int xTaskNotifyWait(uint32_t, uint32_t, uint32_t *, uint32_t) { return pdTRUE; }
inline int xTaskCreatePinnedToCore(void (*)(void *), const char *, uint32_t, void *,
    unsigned, TaskHandle_t *handle, int) { *handle = reinterpret_cast<void *>(static_cast<uintptr_t>(mockSide + 1)); return pdPASS; }
using esp_err_t = int;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_STATE = 1, ESP_ERR_INVALID_ARG = 2;
