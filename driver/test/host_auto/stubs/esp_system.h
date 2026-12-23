#pragma once
#include <stdexcept>
[[noreturn]] inline void esp_restart(){throw std::runtime_error("restart");}
