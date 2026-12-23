#pragma once
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <type_traits>

using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using portMUX_TYPE = int;
using esp_err_t = int;
constexpr int ESP_OK = 0, pdPASS = 1, pdTRUE = 1, portMUX_INITIALIZER_UNLOCKED = 0;
constexpr uint32_t portMAX_DELAY = 0xFFFFFFFFU;
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
#define pdMS_TO_TICKS(ms) (ms)

class String : public std::string {
 public:
  using std::string::string;
  String(const std::string &value) : std::string(value) {}
  template<class T, typename std::enable_if<std::is_integral<T>::value, int>::type = 0>
  String(T value) : std::string(std::to_string(value)) {}
};
inline String operator+(const char *a, const String &b) { return std::string(a) + std::string(b); }
inline String operator+(const String &a, const char *b) { return std::string(a) + b; }
inline uint64_t mockNowMs = 1000;
inline bool mockTaskFail = false;
inline unsigned mockTaskCreates = 0;
inline uint32_t millis() { return static_cast<uint32_t>(mockNowMs); }
void mockAdvanceMs(uint32_t ms);
inline void vTaskDelay(uint32_t ms) { mockAdvanceMs(ms); }
inline int ulTaskNotifyTake(int, uint32_t) { return 1; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline int xTaskCreatePinnedToCore(void (*)(void *), const char *, uint32_t,
                                  void *, unsigned, TaskHandle_t *handle, int) {
  ++mockTaskCreates;
  if (mockTaskFail) return 0;
  *handle = reinterpret_cast<void *>(1);
  return pdPASS;
}
struct MockESP { [[noreturn]] void restart() { throw std::runtime_error("restart"); } };
inline MockESP ESP;
