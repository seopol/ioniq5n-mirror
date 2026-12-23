#pragma once
#include <Arduino.h>
constexpr int WIFI_AP_STA = 3;
struct MockIP { String toString() { return "192.168.4.1"; } };
struct MockWiFi {
  bool mode(int) { return true; }
  bool softAP(const char *, const char *, uint8_t, int, uint8_t) { return true; }
  MockIP softAPIP() { return {}; }
};
inline MockWiFi WiFi;
