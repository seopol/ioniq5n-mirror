#pragma once
#include "Arduino.h"
constexpr int WIFI_STA = 1, WIFI_AP_STA = 3;
struct MockWiFi { int selectedMode = 0;
  bool mode(int value) { selectedMode = value; return true; } void disconnect() {} };
static MockWiFi WiFi;
