#pragma once
#include "Arduino.h"
inline uint32_t esp_random() { static uint32_t value = 0x12345670; return ++value; }
[[noreturn]] inline void esp_restart() { throw std::runtime_error("restart"); }
