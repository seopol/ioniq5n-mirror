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
struct MockTimer { esp_timer_create_args_t args; uint64_t delay = 0; bool active = false; };
using esp_timer_handle_t = MockTimer *;
inline int64_t esp_timer_get_time() { return mockNowUs; }
inline int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
  *timer = new MockTimer{*args}; return ESP_OK;
}
inline int esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t delay) { timer->delay = delay; timer->active = true; return ESP_OK; }
inline int esp_timer_start_once(esp_timer_handle_t timer, uint64_t delay) { timer->delay = delay; timer->active = true; return ESP_OK; }
inline int esp_timer_stop(esp_timer_handle_t timer) { timer->active = false; return ESP_OK; }
inline int esp_timer_delete(esp_timer_handle_t timer) { delete timer; return ESP_OK; }
