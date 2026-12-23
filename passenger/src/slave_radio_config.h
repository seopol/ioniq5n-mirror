#pragma once
#include <stdint.h>
constexpr uint32_t SLAVE_RF_STACK = 7168;
constexpr uint8_t SLAVE_RF_CORE = 0, SLAVE_RF_PRIORITY = 18;
constexpr int64_t SLAVE_TRANSACTION_US = 30000, SLAVE_RETRY_US = 5000;
constexpr int64_t SLAVE_TX_TIMEOUT_US = 100000;
constexpr int64_t SLAVE_REINIT_US = 20000000, SLAVE_REBOOT_US = 20000000;
constexpr int64_t SLAVE_RECOVERY_PERIOD_US = 500000;
// 최초 부팅부터 운전석 시계와 무관하게 500ms마다 20ms 동안 수신한다.
constexpr int64_t SLAVE_SEARCH_WINDOW_US = 20000;
static_assert(SLAVE_SEARCH_WINDOW_US > 0 &&
              SLAVE_SEARCH_WINDOW_US < SLAVE_RECOVERY_PERIOD_US, "Bounded independent discovery");
constexpr int64_t SLAVE_AP_SETTLE_US = 100000;
constexpr uint16_t SLAVE_MAX_GUARD_US = 20000;
constexpr uint8_t SLAVE_RX_QUEUE_LENGTH = 24, SLAVE_TRACE_LENGTH = 32;
constexpr uint8_t SLAVE_RETIRED_SESSIONS = 8;
