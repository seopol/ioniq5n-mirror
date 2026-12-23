#pragma once
#include "Arduino.h"
struct MockQueue { size_t capacity, size; std::deque<std::vector<uint8_t>> entries; };
using QueueHandle_t = MockQueue *;
inline QueueHandle_t xQueueCreate(size_t capacity, size_t size) { return new MockQueue{capacity, size, {}}; }
inline int xQueueSend(QueueHandle_t q, const void *item, uint32_t) {
  if (q->entries.size() >= q->capacity) return 0;
  const auto *p = static_cast<const uint8_t *>(item);
  q->entries.emplace_back(p, p + q->size); return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void *item, uint32_t) {
  if (q->entries.empty()) return 0;
  memcpy(item, q->entries.front().data(), q->size);
  q->entries.pop_front(); return pdTRUE;
}
inline void xQueueReset(QueueHandle_t q) { q->entries.clear(); }
inline void vQueueDelete(QueueHandle_t q) { delete q; }
