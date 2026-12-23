#pragma once
#include <Arduino.h>
constexpr int TWAI_MODE_NORMAL = 0;
constexpr int TWAI_STATE_STOPPED = 0, TWAI_STATE_RUNNING = 1;
constexpr int TWAI_STATE_BUS_OFF = 2, TWAI_STATE_RECOVERING = 3;
constexpr uint32_t TWAI_ALERT_BUS_OFF = 1, TWAI_ALERT_BUS_RECOVERED = 2;
constexpr uint32_t TWAI_ALERT_RX_QUEUE_FULL = 4, TWAI_ALERT_TX_FAILED = 8;
struct twai_message_t {
  bool extd = false, rtr = false;
  uint32_t identifier = 0;
  uint8_t data_length_code = 0;
  uint8_t data[8]{};
};
struct twai_status_info_t { int state = 0; uint32_t msgs_to_tx = 0, tx_failed_count = 0, tx_error_counter = 0, rx_error_counter = 0; };
struct twai_general_config_t { uint16_t rx_queue_len = 0, tx_queue_len = 0; uint32_t alerts_enabled = 0; };
struct twai_timing_config_t {};
struct twai_filter_config_t { bool single_filter = false; uint32_t acceptance_code = 0, acceptance_mask = 0; };
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) twai_general_config_t{}
#define TWAI_TIMING_CONFIG_500KBITS() twai_timing_config_t{}
esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *);
esp_err_t twai_driver_uninstall();
esp_err_t twai_start();
esp_err_t twai_stop();
esp_err_t twai_initiate_recovery();
esp_err_t twai_receive(twai_message_t *, TickType_t);
esp_err_t twai_read_alerts(uint32_t *, TickType_t);
esp_err_t twai_transmit(const twai_message_t *, TickType_t);
esp_err_t twai_get_status_info(twai_status_info_t *);
