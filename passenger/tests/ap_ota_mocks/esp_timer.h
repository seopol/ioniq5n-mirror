#pragma once
#include <Arduino.h>
#include <algorithm>
constexpr int ESP_TIMER_TASK = 0;
struct esp_timer_create_args_t {
  void (*callback)(void *) = nullptr;
  void *arg = nullptr;
  int dispatch_method = 0;
  const char *name = nullptr;
};
struct MockTimer {
  esp_timer_create_args_t args{};
  bool active = false, deleted = false;
  uint64_t dueMs = 0, periodMs = 0;
};
using esp_timer_handle_t = MockTimer *;
inline MockTimer mockTimer;
inline bool mockTimerCreateFail = false, mockTimerStartFail = false;
inline int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *handle) {
  if (mockTimerCreateFail) return -1;
  mockTimer.args = *args; *handle = &mockTimer; return ESP_OK;
}
inline int esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t us) {
  if (mockTimerStartFail) return -1;
  timer->periodMs = us / 1000; assert(timer->periodMs > 0);
  timer->dueMs = mockNowMs + timer->periodMs; timer->active = true;
  return ESP_OK;
}
inline int esp_timer_delete(esp_timer_handle_t timer) {
  timer->active = false; timer->deleted = true; return ESP_OK;
}
inline void mockAdvanceMs(uint32_t ms) {
  const uint64_t end = mockNowMs + ms;
  while (mockTimer.active && mockTimer.dueMs <= end) {
    mockNowMs = mockTimer.dueMs;
    mockTimer.dueMs += mockTimer.periodMs;
    mockTimer.args.callback(mockTimer.args.arg);
  }
  mockNowMs = end;
}
