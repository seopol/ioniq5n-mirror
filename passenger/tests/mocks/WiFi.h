#pragma once
#include "Arduino.h"
constexpr int WIFI_STA = 1;
struct MockWiFi { bool mode(int) { return true; } void disconnect() {} };
static MockWiFi WiFi;
