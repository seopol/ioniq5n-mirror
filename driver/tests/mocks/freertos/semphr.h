#pragma once
#include "Arduino.h"
#ifndef pdMS_TO_TICKS
#define pdMS_TO_TICKS(x) (x)
#endif
struct MockSemaphore { bool ready = false; };
using SemaphoreHandle_t = MockSemaphore *;
static void (*mockOnSemaphoreWait)() = nullptr;
inline SemaphoreHandle_t xSemaphoreCreateBinary() { return new MockSemaphore{}; }
inline int xSemaphoreGive(SemaphoreHandle_t s) { s->ready = true; return pdTRUE; }
inline int xSemaphoreTake(SemaphoreHandle_t s, uint32_t) {
  if (!s->ready && mockOnSemaphoreWait) mockOnSemaphoreWait();
  if (!s->ready) return 0;
  s->ready = false; return pdTRUE;
}
inline void vSemaphoreDelete(SemaphoreHandle_t s) { delete s; }
