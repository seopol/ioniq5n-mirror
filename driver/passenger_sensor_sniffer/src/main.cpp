#include <Arduino.h>
#include <esp_err.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "sniffer_config.h"
#include "sniffer_parser.h"

namespace {
struct CapturedSample {
  sniffer::SensorSample sensor;
  uint32_t receivedMs;
};
QueueHandle_t g_latestSample = nullptr;
sniffer::SampleTracker g_tracker;
CapturedSample g_pending{};
bool g_hasPending = false;
bool g_haveSample = false;
bool g_consoleConnected = false;
bool g_liveLineOpen = false;
size_t g_liveLineWidth = 0;
uint32_t g_lastSampleMs = 0;
uint32_t g_lastPrintMs = 0;
uint32_t g_lastWaitNoticeMs = 0;

[[noreturn]] void fail(const char *operation, esp_err_t error) {
  for (;;) {
    if (Serial) Serial.printf("[ERROR] %s: %s (%d)\n", operation, esp_err_to_name(error), error);
    delay(1000);
  }
}
void requireOk(const char *operation, esp_err_t result) {
  if (result != ESP_OK) fail(operation, result);
}

void onRadioFrame(void *buffer, wifi_promiscuous_pkt_type_t type) {
  if (!buffer || type != WIFI_PKT_MGMT) return;
  const auto *packet = static_cast<const wifi_promiscuous_pkt_t *>(buffer);
  if (packet->rx_ctrl.rx_state != 0 || packet->rx_ctrl.sig_len < 4 ||
      packet->rx_ctrl.channel != sniffer::WIFI_CHANNEL) return;
  CapturedSample value{};
  // ESP-IDF 4.4 rx_ctrl.sig_len includes FCS. The parser receives only MAC/body bytes.
  if (!sniffer::decodePassengerFrame(packet->payload, packet->rx_ctrl.sig_len - 4,
                                    sniffer::PASSENGER_MAC, value.sensor)) return;
  value.receivedMs = millis();
  // Wi-Fi callback only parses/copies; USB output is handled by loop().
  xQueueOverwrite(g_latestSample, &value);
}

void beginSniffer() {
  requireOk("esp_netif_init", esp_netif_init());
  const esp_err_t events = esp_event_loop_create_default();
  if (events != ESP_OK && events != ESP_ERR_INVALID_STATE) fail("event_loop", events);
  wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
  config.nvs_enable = 0;
  requireOk("esp_wifi_init", esp_wifi_init(&config));
  requireOk("Wi-Fi RAM storage", esp_wifi_set_storage(WIFI_STORAGE_RAM));
  // NULL mode creates no STA/AP interface. No association, scanning, or ESP-NOW TX.
  requireOk("Wi-Fi NULL mode", esp_wifi_set_mode(WIFI_MODE_NULL));
  requireOk("esp_wifi_start", esp_wifi_start());
  requireOk("Wi-Fi channel", esp_wifi_set_channel(sniffer::WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
  wifi_promiscuous_filter_t filter{};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  requireOk("management filter", esp_wifi_set_promiscuous_filter(&filter));
  requireOk("RX callback", esp_wifi_set_promiscuous_rx_cb(onRadioFrame));
  requireOk("promiscuous RX", esp_wifi_set_promiscuous(true));
}

void printBanner() {
  Serial.println("\nPassenger mirror sensor sniffer - RX ONLY");
  Serial.printf("Channel=%u  Passenger=%02X:%02X:%02X:%02X:%02X:%02X\n",
      sniffer::WIFI_CHANNEL, sniffer::PASSENGER_MAC[0], sniffer::PASSENGER_MAC[1],
      sniffer::PASSENGER_MAC[2], sniffer::PASSENGER_MAC[3],
      sniffer::PASSENGER_MAC[4], sniffer::PASSENGER_MAC[5]);
  Serial.println("H=horizontal, V=vertical. Idle: about 500ms; Active: display up to 10Hz.");
  Serial.println(sniffer::UPDATE_IN_PLACE ? "Display: same-line update." : "Display: timestamped log lines.");
  Serial.println("Keep both installed boards in normal mode, not OTA AP mode.");
}

size_t printVoltage(const char *axis, uint16_t mv, bool valid, bool showMillivolts) {
  size_t width = Serial.printf("%s=%u.%03uV", axis, static_cast<unsigned>(mv / 1000),
      static_cast<unsigned>(mv % 1000));
  if (showMillivolts) width += Serial.printf(" (%umV)", static_cast<unsigned>(mv));
  if (!valid) width += Serial.print(" [INVALID]");
  return width;
}
void finishLiveLine() {
  if (g_liveLineOpen) Serial.println();
  g_liveLineOpen = false;
  g_liveLineWidth = 0;
}
void printSample(const CapturedSample &capture) {
  const auto &s = capture.sensor;
  const char *mode = s.mode == MirrorSyncMode::Idle ? "IDLE" : "ACTIVE";
  size_t width = 0;
  if (sniffer::UPDATE_IN_PLACE) {
    Serial.print('\r');
    width = Serial.printf("%-6s  ", mode);
  } else {
    width = Serial.printf("%8lums  %-6s  ", static_cast<unsigned long>(capture.receivedMs), mode);
  }
  width += printVoltage("H", s.horizontalMv, (s.validMask & MIRROR_SYNC_VALID_H) != 0,
                        !sniffer::UPDATE_IN_PLACE);
  width += Serial.print("  ");
  width += printVoltage("V", s.verticalMv, (s.validMask & MIRROR_SYNC_VALID_V) != 0,
                        !sniffer::UPDATE_IN_PLACE);
  width += Serial.printf("  seq=%lu", static_cast<unsigned long>(s.sequence));
  if (sniffer::UPDATE_IN_PLACE) {
    // Blank any suffix left by a longer preceding value or an INVALID marker.
    for (size_t column = width; column < g_liveLineWidth; ++column) Serial.print(' ');
    Serial.print('\r');
    g_liveLineWidth = width;
    g_liveLineOpen = true;
  } else {
    Serial.println();
  }
}
}  // namespace

void setup() {
  Serial.begin(sniffer::SERIAL_BAUD);
  const uint32_t started = millis();
  while (!Serial && millis() - started < 2000) delay(10);
  g_latestSample = xQueueCreate(1, sizeof(CapturedSample));
  if (!g_latestSample) fail("sample queue", ESP_ERR_NO_MEM);
  beginSniffer();
  g_lastSampleMs = g_lastWaitNoticeMs = millis();
}

void loop() {
  const bool connected = static_cast<bool>(Serial);
  if (connected && !g_consoleConnected) {
    g_liveLineOpen = false;
    g_liveLineWidth = 0;
    printBanner();
  }
  g_consoleConnected = connected;
  CapturedSample captured{};
  if (xQueueReceive(g_latestSample, &captured, pdMS_TO_TICKS(20)) == pdTRUE &&
      g_tracker.accept(captured.sensor)) {
    g_pending = captured;
    g_hasPending = true;
    g_haveSample = true;
    g_lastSampleMs = captured.receivedMs;
  }
  const uint32_t now = millis();
  if (connected && g_hasPending &&
      now - g_lastPrintMs >= sniffer::MIN_PRINT_INTERVAL_MS) {
    // Never print a cached measurement as if it were a fresh live sample.
    if (now - g_pending.receivedMs < sniffer::NO_SAMPLE_NOTICE_MS) printSample(g_pending);
    g_hasPending = false;
    g_lastPrintMs = now;
  }
  if (connected && now - g_lastSampleMs >= sniffer::NO_SAMPLE_NOTICE_MS &&
      now - g_lastWaitNoticeMs >= sniffer::NO_SAMPLE_NOTICE_MS) {
    finishLiveLine();
    Serial.printf("[WAIT] %s passenger sensor sample for %lums (channel %u).\n",
        g_haveSample ? "No new" : "No", static_cast<unsigned long>(now - g_lastSampleMs),
        sniffer::WIFI_CHANNEL);
    g_lastWaitNoticeMs = now;
  }
}
