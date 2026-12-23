#pragma once
#include "Arduino.h"
using esp_timer_cb_t = void (*)(void *);
constexpr int ESP_TIMER_TASK = 0;
struct esp_timer_create_args_t {
  esp_timer_cb_t callback = nullptr;
  void *arg = nullptr;
  int dispatch_method = 0;
  const char *name = nullptr;
  bool skip_unhandled_events = false;
};
struct MockTimer { esp_timer_create_args_t args; uint64_t delay = 0; int side = 0;
  int64_t due = 0; uint64_t period = 0; bool active = false; bool deleted = false; };
static std::vector<MockTimer *> mockTimers;
using esp_timer_handle_t = MockTimer *;
// 운전석 타이머에 영향을 주지 않도록 지정한 타이머 하나에만 오류를 발생시킨다.
static esp_timer_handle_t mockFailStartOnceTimer = nullptr;
inline int64_t esp_timer_get_time() { return mockNowUs + mockClockOffset[mockSide]; }
inline int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
  *timer = new MockTimer{*args}; (*timer)->side = mockSide; mockTimers.push_back(*timer); return ESP_OK;
}
inline int esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t delay) {
  timer->delay = timer->period = delay; timer->due = mockNowUs + delay; timer->active = true; return ESP_OK;
}
inline int esp_timer_start_once(esp_timer_handle_t timer, uint64_t delay) {
  if (timer == mockFailStartOnceTimer) {
    mockFailStartOnceTimer = nullptr;
    return ESP_ERR_INVALID_STATE;
  }
  timer->delay = delay; timer->period = 0; timer->due = mockNowUs + delay; timer->active = true; return ESP_OK;
}
inline int esp_timer_stop(esp_timer_handle_t timer) { timer->active = false; return ESP_OK; }
inline int esp_timer_delete(esp_timer_handle_t timer) { timer->active = false; timer->deleted = true; return ESP_OK; }
