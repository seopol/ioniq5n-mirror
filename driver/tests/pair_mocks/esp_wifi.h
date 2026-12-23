#pragma once
#include "Arduino.h"
#define WIFI_STA_DISCONNECTED_PM_ENABLED true
constexpr int WIFI_IF_STA = 0, WIFI_SECOND_CHAN_NONE = 0;
inline int esp_wifi_set_mac(int, const uint8_t *) { return ESP_OK; }
inline int esp_wifi_set_channel(uint8_t, int) { return ESP_OK; }
inline esp_err_t esp_wifi_force_wakeup_acquire() {
  ++mockAcquires; if (++mockWakeRefs[mockSide] != 1) throw std::runtime_error("duplicate acquire"); return ESP_OK;
}
inline esp_err_t esp_wifi_force_wakeup_release() {
  if (mockOnRelease) mockOnRelease(mockSide);
  ++mockReleases; if (--mockWakeRefs[mockSide] != 0) throw std::runtime_error("unmatched release"); return ESP_OK;
}
inline esp_err_t esp_wifi_set_connectionless_wake_interval(uint16_t) { return ESP_OK; }
