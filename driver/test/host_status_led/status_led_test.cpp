// Real LED service; only NeoPixel output and FreeRTOS critical sections mocked.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../../src/system/status_led.cpp"

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)

int main(int argc, char **argv) {
  CHECK(argc == 2);
  const char *name = argv[1];
  if (!std::strcmp(name,"early_ap")) statusLedShowApMode();
  statusLedService(true);
  CHECK(mockPixelShows.empty());
  statusLedBegin();
  CHECK(mockPixelBegins == 1 && mockPixelBrightness == STATUS_LED_BRIGHTNESS);
  CHECK(mockPixelShows.size() == 1 && mockPixelShows.back() == 0xFF0000);

  if (!std::strcmp(name,"normal")) {
    for (int i=0;i<1000;++i) statusLedService(false);
    CHECK(mockPixelShows.size() == 1);
    statusLedService(true);
    CHECK(mockPixelShows.size() == 2 && mockPixelShows.back() == 0x0000FF);
    for (int i=0;i<1000;++i) statusLedService(true);
    CHECK(mockPixelShows.size() == 2);
    statusLedService(false);
    CHECK(mockPixelShows.size() == 3 && mockPixelShows.back() == 0xFF0000);
    statusLedService(true);
    CHECK(mockPixelShows.size() == 4 && mockPixelShows.back() == 0x0000FF);
    statusLedShowApMode();
    CHECK(mockPixelShows.size() == 4); // AP task does not output the pixel.
    statusLedService(false);
    CHECK(mockPixelShows.size() == 5 && mockPixelShows.back() == 0x00FF00);
  } else {
    CHECK(!std::strcmp(name,"early_ap") || !std::strcmp(name,"ap_from_red"));
    statusLedShowApMode();
    CHECK(mockPixelShows.size() == 1);
    statusLedService(true);
    CHECK(mockPixelShows.size() == 2 && mockPixelShows.back() == 0x00FF00);
  }
  const auto count = mockPixelShows.size();
  for (int i=0;i<1000;++i) { statusLedService(i % 2); statusLedShowApMode(); }
  CHECK(mockPixelShows.size() == count && mockPixelShows.back() == 0x00FF00);
  statusLedBegin();
  CHECK(mockPixelBegins == 1 && mockPixelShows.size() == count);
  CHECK(mockPixelSets == mockPixelShows.size());
  std::printf("PASS LED %s\n", name);
}
