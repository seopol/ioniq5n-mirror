#pragma once
#include <stdint.h>
extern int64_t autoClockUs;
inline int64_t esp_timer_get_time(){return autoClockUs;}
