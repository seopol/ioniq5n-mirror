#pragma once
#include <Arduino.h>
using shutdown_handler_t = void (*)(void);
esp_err_t esp_register_shutdown_handler(shutdown_handler_t);
[[noreturn]] void esp_restart();
