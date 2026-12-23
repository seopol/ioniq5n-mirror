// Compile the production controller/storage, replacing only hardware and NVS I/O.
#include <algorithm>
#include <array>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include "../../src/storage/mirror_position_storage.cpp"
#include "../../src/storage/mirror_tuning.cpp"
#include "../../src/control/lead_stop_learning.cpp"
#include "../../src/control/mirror_control.cpp"

namespace {
uint32_t clockMs = 1000;
uint32_t startedMs = 1000;
uint32_t modeRequestedMs = 0;
uint32_t durationMs = 0;
CanRxSnapshot canInput{};
MirrorSensorSnapshot sensorInput{};
MirrorPositionSet actual{};
bool rightStream = true;
bool leftStream = true;
bool acceptActive = true;
bool refreshGear = true;
bool moveMotors = true;
bool failTransmit = false;
bool driverApStarted = false;
bool recoveryApStarted = false;
unsigned passengerApCalls=0, modeCallsAfterAp=0;
uint32_t apIssuedMs=0;
bool holdApPending=false;
bool recoveryEnabled = true;
PassengerApRequestStatus passengerApStatus = PassengerApRequestStatus::Idle;
std::function<void(uint32_t)> event;
std::string scenario;
struct EndRun {};

void check(bool condition, const char *description) {
  if (!condition) throw std::runtime_error(scenario + ": " + description +
                                          " at " + std::to_string(clockMs - startedMs));
}
#define CHECK(x) check((x), #x)

MirrorPositionSet p1Normal{1000, 1500, 1100, 1600};
MirrorPositionSet p1Reverse{900, 1200, 1000, 1300};
MirrorPositionSet p2Normal{1700, 2100, 1800, 2200};
MirrorPositionSet p2Reverse{1600, 1800, 1700, 1900};
bool equal(const MirrorPositionSet &a, const MirrorPositionSet &b) {
  return std::memcmp(&a, &b, sizeof(a)) == 0;
}
bool near(const MirrorPositionSet &a, const MirrorPositionSet &b) {
  return voltageDifference(a.leftHorizontalMv,b.leftHorizontalMv) <= 100 &&
      voltageDifference(a.leftVerticalMv,b.leftVerticalMv) <= 100 &&
      voltageDifference(a.rightHorizontalMv,b.rightHorizontalMv) <= 100 &&
      voltageDifference(a.rightVerticalMv,b.rightVerticalMv) <= 100;
}
void lever(uint8_t position) {
  canInput.mirrorValid = true;
  canInput.mirrorState = position;
  ++canInput.mirrorRxCount;
  canInput.mirrorSwitchValid = true;
  canInput.mirrorSwitchState = position;
  ++canInput.mirrorSwitchRxCount;
}
void manual(MirrorMoveCommand command) {
  canInput.mirrorValid = true;
  canInput.mirrorState = static_cast<uint8_t>(command);
  ++canInput.mirrorRxCount;
}
void gear(uint8_t position) {
  canInput.gearValid = true;
  canInput.gearState = position;
  canInput.gearLastMs = clockMs;
}
void seed(bool second = true) {
  mirrorPositionStorageSaveNormal(MirrorProfileId::Profile1, p1Normal);
  mirrorPositionStorageSaveReverse(MirrorProfileId::Profile1, p1Reverse);
  if (second) {
    mirrorPositionStorageSaveNormal(MirrorProfileId::Profile2, p2Normal);
    mirrorPositionStorageSaveReverse(MirrorProfileId::Profile2, p2Reverse);
  }
}
void reset(const char *name, bool second = true) {
  scenario = name;
  FakeNvs::data.clear(); FakeNvs::writes.clear(); FakeNvs::failKey.clear();
  g_controlState = SharedControlState{};
  g_activeProfile = MirrorProfileId::Profile1;
  for (auto &memory : g_profileMemories) memory = MirrorPositionMemory{};
  g_mirrorControlTaskHandle = nullptr; g_mirrorTxTaskHandle = nullptr;
  clockMs = startedMs = 1000;
  sensorInput = MirrorSensorSnapshot{};
  sensorInput.mode = MirrorSensorMode::Idle;
  canInput = CanRxSnapshot{};
  actual = p1Normal;
  rightStream = leftStream = acceptActive = refreshGear = moveMotors = true;
  driverApStarted = false; recoveryEnabled = true; failTransmit = false;
  passengerApStatus = PassengerApRequestStatus::Idle;
  event = {};
  gear(GEAR_STATE_DRIVE); lever(MIRROR_SWITCH_DRIVER_AUTO);
  seed(second);
}
void motorStep(MirrorMoveCommand command) {
  switch (command) {
    case MirrorMoveCommand::LeftMirrorUp: actual.leftVerticalMv += 50; break;
    case MirrorMoveCommand::LeftMirrorDown: actual.leftVerticalMv -= 50; break;
    case MirrorMoveCommand::LeftMirrorRight: actual.leftHorizontalMv += 50; break;
    case MirrorMoveCommand::LeftMirrorLeft: actual.leftHorizontalMv -= 50; break;
    case MirrorMoveCommand::RightMirrorUp: actual.rightVerticalMv -= 50; break;
    case MirrorMoveCommand::RightMirrorDown: actual.rightVerticalMv += 50; break;
    case MirrorMoveCommand::RightMirrorRight: actual.rightHorizontalMv -= 50; break;
    case MirrorMoveCommand::RightMirrorLeft: actual.rightHorizontalMv += 50; break;
  }
}
void run(uint32_t duration, std::function<void(uint32_t)> events = {}) {
  durationMs = duration; event = events;
  CHECK(mirrorControlBegin());
  FakeNvs::writes.clear();
  try { mirrorControlTask(nullptr); }
  catch (const EndRun &) {}
}
void noTargetWrites() {
  for (const auto &key : FakeNvs::writes) {
    CHECK(key != "mirrorPos:normal" && key != "mirrorPos:reverse" &&
          key != "mirrorPos2:normal" && key != "mirrorPos2:reverse");
  }
}
void checkStoredTargets() {
  CHECK(equal(g_profileMemories[0].normal, p1Normal));
  CHECK(equal(g_profileMemories[0].reverse, p1Reverse));
  CHECK(equal(g_profileMemories[1].normal, p2Normal));
  CHECK(equal(g_profileMemories[1].reverse, p2Reverse));
}
}  // namespace

uint32_t millis() { return clockMs; }
TickType_t xTaskGetTickCount() { return clockMs; }
void vTaskDelayUntil(TickType_t *wake, TickType_t period) {
  clockMs += period; *wake = clockMs;
  static uint32_t generation=UINT32_MAX, nextSlot=0;
  static bool nextLeft=true;
  if (clockMs == startedMs + period) generation=UINT32_MAX;
  if (g_controlState.timerRunning) {
    if (generation != g_controlState.timerGeneration) {
      generation=g_controlState.timerGeneration;
      nextSlot=clockMs-period+mirrorTuning().slotMs;
      nextLeft=true;
    }
    if (clockMs >= nextSlot) {
      const auto state=g_controlState;
      transmitMirrorSlot(state,nextLeft);
      nextLeft=!nextLeft;
      nextSlot+=mirrorTuning().slotMs;
    }
  }
  if (event) event(clockMs - startedMs);
#ifdef PROFILE_TEST_TRACE
  if (scenario.find("Normal auto move interrupted") == 0 && clockMs % 500 == 0) {
    std::cerr << clockMs - startedMs << " stage=" << static_cast<int>(g_controlState.stage)
              << " actual=" << actual.leftHorizontalMv << ',' << actual.leftVerticalMv
              << ',' << actual.rightHorizontalMv << ',' << actual.rightVerticalMv
              << '\n';
  }
#endif
  if (refreshGear && canInput.gearValid) canInput.gearLastMs = clockMs;
  if (clockMs % 200 == 0 && canInput.mirrorSwitchValid) ++canInput.mirrorSwitchRxCount;
  const auto periodMs = sensorInput.mode == MirrorSensorMode::Active ? 20U : 500U;
  if (clockMs % periodMs == 0) {
    if (leftStream) {
      sensorInput.leftHorizontalPositionSensorMv = actual.leftHorizontalMv;
      sensorInput.leftVerticalPositionSensorMv = actual.leftVerticalMv;
      sensorInput.leftHorizontalValid = sensorInput.leftVerticalValid = true;
      sensorInput.leftActiveSampleUs = int64_t(clockMs)*1000; sensorInput.leftLastMs = clockMs; ++sensorInput.leftSampleCount;
    }
    if (rightStream) {
      sensorInput.rightHorizontalPositionSensorMv = actual.rightHorizontalMv;
      sensorInput.rightVerticalPositionSensorMv = actual.rightVerticalMv;
      sensorInput.rightHorizontalValid = sensorInput.rightVerticalValid = true;
      sensorInput.rightActiveSampleUs = int64_t(clockMs)*1000; sensorInput.rightLastMs = clockMs; ++sensorInput.rightPacketCount;
    }
  }
  if (clockMs - startedMs >= durationMs) throw EndRun{};
}
bool canBusReadyForRetry() { return !canInput.recovery.offline; }
CanRxSnapshot canBusGetSnapshot() { return canInput; }
MirrorSensorSnapshot mirrorSensorsGetSnapshot() {
  auto snapshot = sensorInput;
  const auto period = snapshot.mode == MirrorSensorMode::Active ? 20U : 500U;
  if (clockMs - snapshot.leftLastMs > period * 5U) snapshot.leftHorizontalValid = snapshot.leftVerticalValid = false;
  if (clockMs - snapshot.rightLastMs > period * 5U) {
    snapshot.rightHorizontalValid = snapshot.rightVerticalValid = false;
  }
  return snapshot;
}
bool mirrorSensorsSetMode(MirrorSensorMode mode) {
  if(passengerApCalls) { ++modeCallsAfterAp; std::cout<<"MODE_AFTER_AP t="<<(clockMs-startedMs)<<" mode="<<static_cast<int>(mode)<<"\n"; }
  sensorInput.mode = mode; modeRequestedMs = clockMs;
  sensorInput.rightModeCommandAcknowledged = false;
  sensorInput.rightModeCommandFailed = false;
  ++sensorInput.rightCommandSequence;
  if (mode == MirrorSensorMode::Active) {
    sensorInput.leftHorizontalValid = sensorInput.leftVerticalValid = false;
    sensorInput.rightHorizontalValid = sensorInput.rightVerticalValid = false;
  }
  return true;
}
void mirrorSensorsService() {
  if (sensorInput.mode == MirrorSensorMode::Active) {
    if (acceptActive) {
      sensorInput.rightModeCommandAcknowledged = true;
      sensorInput.rightCommandAckPeriodMs = MIRROR_SENSOR_ACTIVE_PERIOD_MS;
    } else if (clockMs - modeRequestedMs >= 1000) {
      sensorInput.rightModeCommandFailed = true;
    }
  }
}
bool mirrorSensorsRequestPassengerApMode() {
  ++passengerApCalls; apIssuedMs=clockMs-startedMs; CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle); std::cout<<"AP_REQUEST t="<<(clockMs-startedMs)<<"\n"; passengerApStatus = holdApPending ? PassengerApRequestStatus::Pending : PassengerApRequestStatus::Acknowledged; return true;
}
PassengerApRequestStatus mirrorSensorsGetPassengerApRequestStatus() { return passengerApStatus; }
void mirrorSensorsClearPassengerApRequestStatus() { passengerApStatus = PassengerApRequestStatus::Idle; }
void mirrorSensorsSetCommunicationRecoveryEnabled(bool enabled) { recoveryEnabled = enabled; }
void requestStartApMode() { driverApStarted = true; apIssuedMs=clockMs-startedMs; CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle); }
void requestStartRecoveryApMode() {
  recoveryApStarted = true;
  apIssuedMs = clockMs - startedMs;
  CHECK(!g_controlState.timerRunning && sensorInput.mode == MirrorSensorMode::Idle);
}
esp_err_t mirrorSendMoveCommand(MirrorMoveCommand command, TickType_t) {
  if (failTransmit) return -1;
  if (moveMotors) motorStep(command);
  else if (scenario!="passenger_limit" &&
           clockMs-startedMs < (scenario=="fault_wait_driver" || scenario=="cancel_stale_gear" ? 15000U :
                                scenario=="wait_driver" ? 11500U : 9500U)) {
    // Keep a moving signal away from both profiles' targets.
    actual.leftVerticalMv = actual.leftVerticalMv==800 ? 820 : 800;
    actual.rightVerticalMv = actual.rightVerticalMv==850 ? 870 : 850;
  }
  return ESP_OK;
}



int main(int argc,char **argv) {
 try {
  CHECK(argc==2); const std::string name=argv[1];
  if (name == "recovery_ap" || name == "recovery_leave_n" ||
      name == "recovery_stale_n" || name == "recovery_window") {
    reset(name.c_str());
    gear(GEAR_STATE_NEUTRAL);
    acceptActive = rightStream = false;
    if (name == "recovery_stale_n") refreshGear = false;
    run(12000, [&](uint32_t t) {
      if (t == 800) lever(MIRROR_SWITCH_NEUTRAL);
      if (t == 1000) lever(MIRROR_SWITCH_PASSENGER);
      if (t == 1200) lever(MIRROR_SWITCH_PASSENGER);
      if (t == 1500) lever(MIRROR_SWITCH_DRIVER_AUTO);
      if (t == 2000) lever(MIRROR_SWITCH_PASSENGER);
      if (t == 2500) lever(MIRROR_SWITCH_DRIVER_AUTO);
      if (t == 2520) CHECK(!recoveryApStarted);
      if (t == 2600 && name == "recovery_leave_n") gear(GEAR_STATE_DRIVE);
      const uint32_t lastToggle = name == "recovery_window" ? 9200 :
          (name == "recovery_stale_n" ? 6000 : 3000);
      if (t == lastToggle) lever(MIRROR_SWITCH_PASSENGER);
      if (t == lastToggle + 40) CHECK(recoveryApStarted == (name == "recovery_ap"));
    });
    CHECK(!driverApStarted && passengerApCalls == 0);
    if (name == "recovery_ap") {
      CHECK(apIssuedMs == 3000 && !recoveryEnabled && !g_controlState.timerRunning);
      for (const auto &key : FakeNvs::writes) CHECK(key == "mirrorEvents:history");
    }
    std::cout << "PASS " << name << "\n";
    return 0;
  }
  if(name=="offline_driver" || name=="offline_passenger" ||
     name=="fault_wait_driver" || name=="fault_cancel_gear_driver" ||
     name=="fault_cancel_direction_driver" || name=="offline_no_positions_driver") {
    reset(name.c_str());gear(GEAR_STATE_PARK);holdApPending=true;
    const bool wait=name=="fault_wait_driver";
    const bool cancel=name.find("fault_cancel_")==0;
    const bool passenger=name=="offline_passenger";
    if(wait)moveMotors=false;
    else {acceptActive=false;rightStream=false;}
    if(name=="offline_no_positions_driver") {
      FakeNvs::data.erase("mirrorPos");FakeNvs::data.erase("mirrorPos2");
    }
    run(wait?18000:11000,[&](uint32_t t){
      if(t==1000)lever(MIRROR_SWITCH_PASSENGER);
      if(t==1500)lever(MIRROR_SWITCH_DRIVER_AUTO);
      if(t==2000)lever(MIRROR_SWITCH_PASSENGER);
      if(t==2500)lever(MIRROR_SWITCH_DRIVER_AUTO);
      if(passenger && t==3000)lever(MIRROR_SWITCH_PASSENGER);
      if(name=="fault_cancel_gear_driver" && t==8000)gear(GEAR_STATE_DRIVE);
      if(name=="fault_cancel_direction_driver" && t==9000)manual(MirrorMoveCommand::LeftMirrorUp);
      if(wait && t==9020)CHECK(!driverApStarted && g_controlState.timerRunning);
    });
    CHECK(passengerApCalls==0);
    if(cancel || passenger)CHECK(!driverApStarted);
    else {
      CHECK(driverApStarted && !recoveryEnabled && apIssuedMs>=9000);
      CHECK(!g_controlState.timerRunning && !g_controlState.automationEnabled);
      CHECK(sensorInput.mode==MirrorSensorMode::Idle);
      if(wait)CHECK(apIssuedMs>12000);
    }
    for (const auto &key : FakeNvs::writes) CHECK(key == "mirrorEvents:history");
    std::cout<<"PASS service AP "<<name<<" issued_ms="<<apIssuedMs<<"\n";
    return 0;
  }
  const bool limited=name=="passenger_limit";
  const bool idle=name=="idle_driver" || name=="idle_passenger";
  const bool passenger=name!="idle_driver" && name!="wait_driver" && name!="cancel_stale_gear";
  const bool cancel=name.find("cancel_")==0;
  if(idle || name=="stale_park")p2Normal=p1Normal;
  reset(name.c_str()); gear(GEAR_STATE_PARK);holdApPending=true;
  if(!idle && name!="stale_park")moveMotors=false;
  if(name=="stale_park")refreshGear=false;
  if(name=="cancel_control_fault")failTransmit=true;
  if(name=="cancel_prepare")acceptActive=false;
  run(idle || name=="stale_park" ? 10000:18000,[&](uint32_t t){
    if(t==1000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==1500)lever(MIRROR_SWITCH_DRIVER_AUTO);
    if(t==2000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==2500)lever(MIRROR_SWITCH_DRIVER_AUTO);
    if(passenger && t==3000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==9020 && !limited && !idle && name!="stale_park")CHECK(!driverApStarted && passengerApCalls==0);
    if(name=="cancel_gear" && t==9400)gear(GEAR_STATE_DRIVE);
    if(name=="cancel_switch" && t==9400)lever(MIRROR_SWITCH_NEUTRAL);
    if(name=="cancel_direction" && t==9400)manual(MirrorMoveCommand::LeftMirrorUp);
    if(name=="cancel_stale_gear" && t==9020) {
      refreshGear=false;
      canInput.gearLastMs = clockMs - REVERSE_GEAR_STALE_TIMEOUT_MS - 1;
    }
    if(name=="cancel_stale_gear" && t==15000)actual=p1Normal;
    if(name=="cancel_timeout" && t==9400) {clockMs+=AP_ENTRY_IDLE_WAIT_TIMEOUT_MS;gear(GEAR_STATE_PARK);durationMs+=AP_ENTRY_IDLE_WAIT_TIMEOUT_MS;}
    if(!idle && name!="stale_park" && name!="cancel_control_fault" && t==9500)actual=p2Normal;
    if(name=="wait_driver" && t==11500)actual=p1Normal;
  });
  if(cancel || name=="stale_park")CHECK(!driverApStarted && passengerApCalls==0);
  else if(passenger)CHECK(!driverApStarted && passengerApCalls==1);
  else CHECK(driverApStarted && passengerApCalls==0 && !recoveryEnabled);
  if(!cancel && name!="stale_park") {
    CHECK(apIssuedMs>=9000);
    if(!idle && !limited)CHECK(apIssuedMs>9500);
    if(limited)CHECK(apIssuedMs<=9200);
  }
  CHECK(modeCallsAfterAp==0);
  std::cout<<"PASS AP reservation "<<name<<" issued_ms="<<apIssuedMs<<"\n";
 }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
