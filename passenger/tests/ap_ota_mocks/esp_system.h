#pragma once
#include <Arduino.h>
[[noreturn]] inline void esp_restart() { ESP.restart(); }
