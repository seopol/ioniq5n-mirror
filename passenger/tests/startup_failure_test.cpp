#include <Arduino.h>
#include <cstdlib>
static uint32_t waitedMs=0;
inline void delay(uint32_t ms) { waitedMs+=ms; }
inline void vTaskDelay(uint32_t ms) { waitedMs+=ms; }
#define pdMS_TO_TICKS(ms) (ms)
#include "../src/main.cpp"
static int failure=0,apCalls=0,sensorCalls=0,ledCalls=0,linCalls=0;
bool linPowerBegin() { ++linCalls; return failure!=3; }
void linPowerWaitBeforeRestart() { if(failure!=3) vTaskDelay(10200); }
bool apOtaBegin() { ++apCalls; return failure!=1; }
bool passengerMirrorSensorsBegin() { ++sensorCalls; return failure!=2; }
void statusLedBegin() { if(linCalls!=1) throw std::runtime_error("LIN must start first"); ++ledCalls; }
void statusLedService(bool) {}
namespace slave_radio { bool isOnline(){return false;} bool handleCommand(const char*){return false;} }
int main(int argc,char **argv) {
  if(argc!=2) return 2;
  failure=std::atoi(argv[1]); bool restarted=false;
  try { setup(); } catch(const std::runtime_error &e) { restarted=!std::strcmp(e.what(),"restart"); }
  const bool linFailed = failure==3;
  if(linCalls!=1 || ledCalls!=(linFailed?0:1) || apCalls!=(linFailed?0:1) ||
      sensorCalls!=((failure==1 || linFailed)?0:1) || restarted!=(failure!=0) ||
      waitedMs!=(linFailed?1000U:failure?11500U:300U)) return 1;
  std::printf("PASS startup failure=%d restart=%d waited_ms=%lu\n",failure,restarted,(unsigned long)waitedMs);
}
