#include "status_led.h"

#include <Adafruit_NeoPixel.h>

#include "passenger_mirror_sensors.h"

namespace {

Adafruit_NeoPixel g_statusPixel(
    STATUS_LED_PIXEL_COUNT,
    STATUS_LED_PIN,
    NEO_GRB + NEO_KHZ800);

portMUX_TYPE g_ledMux = portMUX_INITIALIZER_UNLOCKED;
bool g_apMode = false;  // AP 태스크는 이 플래그만 설정하며 LED를 직접 제어하지 않는다.
bool g_initialized = false;  // setup()과 loop()를 실행하는 태스크에서만 접근한다.
enum class LedColor : uint8_t { Red, Blue, Green };
LedColor g_lastColor = LedColor::Red;

void showColor(uint8_t red, uint8_t green, uint8_t blue) {
  g_statusPixel.setPixelColor(
      0, g_statusPixel.Color(red, green, blue));
  g_statusPixel.show();
}

}  // 익명 네임스페이스 끝

void statusLedBegin() {
  if (g_initialized) return;
  g_statusPixel.begin();
  g_statusPixel.setBrightness(STATUS_LED_BRIGHTNESS);
  showColor(50, 0, 0);
  g_lastColor = LedColor::Red;
  g_initialized = true;
}

void statusLedShowApMode() {
  portENTER_CRITICAL(&g_ledMux);
  g_apMode = true;
  portEXIT_CRITICAL(&g_ledMux);
}

void statusLedService(bool radioOnline) {
  if (!g_initialized) return;
  portENTER_CRITICAL(&g_ledMux);
  const bool apMode = g_apMode;
  portEXIT_CRITICAL(&g_ledMux);
  const LedColor color = apMode ? LedColor::Green
      : radioOnline ? LedColor::Blue : LedColor::Red;
  if (color == g_lastColor) return;
  if (color == LedColor::Green) showColor(0, 50, 0);
  else if (color == LedColor::Blue) showColor(0, 0, 50);
  else showColor(50, 0, 0);
  g_lastColor = color;
}
