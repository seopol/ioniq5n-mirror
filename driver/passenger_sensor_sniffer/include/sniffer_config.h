#pragma once
#include <stdint.h>

namespace sniffer {
constexpr uint8_t WIFI_CHANNEL = 1;
constexpr uint8_t PASSENGER_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x02, 0x01};
constexpr uint32_t SERIAL_BAUD = 115200;
// true: overwrite one compact terminal line; false: append timestamped log lines.
constexpr bool UPDATE_IN_PLACE = true;
// Idle packets arrive about every 500ms. Limit faster Active output to 10Hz.
constexpr uint32_t MIN_PRINT_INTERVAL_MS = 100;
constexpr uint32_t NO_SAMPLE_NOTICE_MS = 3000;
static_assert(WIFI_CHANNEL >= 1 && WIFI_CHANNEL <= 13, "Invalid Wi-Fi channel");
}  // namespace sniffer
