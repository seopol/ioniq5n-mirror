#pragma once
#include <Arduino.h>
constexpr size_t UPDATE_SIZE_UNKNOWN = 0;
struct MockUpdate {
  bool error = false, running = false, failWrite = false;
  unsigned aborts = 0;
  bool begin(size_t) { error = false; running = true; return true; }
  size_t write(uint8_t *, size_t size) { if (failWrite) { error = true; return 0; } return size; }
  bool end(bool) { running = false; return !error; }
  void abort() { running = false; ++aborts; }
  bool hasError() { return error; }
  unsigned getError() { return error ? 1 : 0; }
};
inline MockUpdate Update;
