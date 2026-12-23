#pragma once
#include <cstdint>
#include <vector>

constexpr int NEO_GRB = 0, NEO_KHZ800 = 0;
static unsigned mockPixelBegins = 0, mockPixelSets = 0;
static uint8_t mockPixelBrightness = 0;
static uint32_t mockPixelPending = 0;
static std::vector<uint32_t> mockPixelShows;

class Adafruit_NeoPixel {
 public:
  Adafruit_NeoPixel(unsigned, unsigned, int) {}
  void begin() { ++mockPixelBegins; }
  void setBrightness(uint8_t brightness) { mockPixelBrightness = brightness; }
  uint32_t Color(uint8_t r, uint8_t g, uint8_t b) {
    return (static_cast<uint32_t>(r) << 16) | (static_cast<uint32_t>(g) << 8) | b;
  }
  void setPixelColor(unsigned, uint32_t color) { ++mockPixelSets; mockPixelPending = color; }
  void show() { mockPixelShows.push_back(mockPixelPending); }
};
