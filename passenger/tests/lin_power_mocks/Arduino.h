#pragma once

#include <cassert>
#include <cstdint>
#include <stdexcept>

#define IRAM_ATTR
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
constexpr int pdPASS = 1;
constexpr int ESP_OK = 0;
constexpr int ESP_ERR_INVALID_STATE = 1;
using esp_err_t = int;
#define pdMS_TO_TICKS(ms) (ms)
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#define portENTER_CRITICAL_ISR(mux) ((void)(mux))
#define portEXIT_CRITICAL_ISR(mux) ((void)(mux))

inline int64_t mockNowUs = 1000000;
inline int mockFailure = 0;
inline int mockSlpLevel = -1;
inline int mockRxdLevel = 1;
inline int64_t mockLastSleepUs = -1;
inline unsigned mockTaskCreations = 0;
inline void (*mockPowerTask)(void *) = nullptr;
inline void (*mockDelayHook)() = nullptr;

inline int xTaskCreatePinnedToCore(void (*entry)(void *), const char *, uint32_t stack,
                                 void *, unsigned priority, TaskHandle_t *handle, int core) {
    assert(core == 1 && priority == 2 && stack >= 2048);
    ++mockTaskCreations;
    if (mockFailure == 9) return 0;
    mockPowerTask = entry;
    *handle = reinterpret_cast<void *>(1);
    return pdPASS;
}
inline void vTaskDelay(uint32_t ticks) {
    mockNowUs += ticks * 1000;
    if (mockDelayHook != nullptr) mockDelayHook();
}
