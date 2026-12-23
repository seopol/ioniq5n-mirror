#pragma once
#include "Arduino.h"
enum esp_now_send_status_t { ESP_NOW_SEND_SUCCESS = 0, ESP_NOW_SEND_FAIL = 1 };
static std::vector<std::vector<uint8_t>> mockSends;
static esp_err_t mockSendResult = ESP_OK;
inline esp_err_t esp_now_send(const uint8_t *, const uint8_t *bytes, size_t length) {
  mockSends.emplace_back(bytes, bytes + length);
  return mockSendResult;
}
inline esp_err_t esp_now_set_wake_window(uint16_t) { return ESP_OK; }
struct esp_now_peer_info_t { uint8_t peer_addr[6]{}; uint8_t channel = 1; int ifidx = 0; bool encrypt = false; };
inline bool esp_now_is_peer_exist(const uint8_t *) { return false; }
inline int esp_now_add_peer(const esp_now_peer_info_t *) { return ESP_OK; }
inline int esp_now_init() { return mockInitOk ? ESP_OK : ESP_ERR_INVALID_STATE; }
inline int esp_now_deinit() { ++mockReinits; return ESP_OK; }
inline int esp_now_register_recv_cb(void (*)(const uint8_t *, const uint8_t *, int)) { return ESP_OK; }
inline int esp_now_register_send_cb(void (*)(const uint8_t *, esp_now_send_status_t)) { return ESP_OK; }

constexpr esp_err_t ESP_ERR_ESPNOW_NOT_INIT = 123;
