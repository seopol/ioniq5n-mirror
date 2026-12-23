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
uint32_t activeAckDelayMs = 0;
bool refreshGear = true;
bool moveMotors = true;
bool failTransmit = false;
bool driverApStarted = false;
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
  activeAckDelayMs = 0;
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
    // Measured passenger hardware; deliberately independent of direction helpers.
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
#ifdef PROFILE_TEST_PRECISE_SLOTS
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
#else
  if (clockMs % mirrorTuning().slotMs == 0 && g_controlState.timerRunning) {
    const bool left = (clockMs / mirrorTuning().slotMs) % 2 == 0;
    const auto state = g_controlState;
    if (left ? state.leftFrameEnabled : state.rightFrameEnabled)
      transmitMirrorSlot(state, left);
  }
#endif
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
    if (acceptActive && clockMs - modeRequestedMs >= activeAckDelayMs) {
      sensorInput.rightModeCommandAcknowledged = true;
      sensorInput.rightCommandAckPeriodMs = MIRROR_SENSOR_ACTIVE_PERIOD_MS;
    } else if (clockMs - modeRequestedMs >= 1000) {
      sensorInput.rightModeCommandFailed = true;
    }
  }
}
bool mirrorSensorsRequestPassengerApMode() {
  passengerApStatus = PassengerApRequestStatus::Acknowledged; return true;
}
PassengerApRequestStatus mirrorSensorsGetPassengerApRequestStatus() { return passengerApStatus; }
void mirrorSensorsClearPassengerApRequestStatus() { passengerApStatus = PassengerApRequestStatus::Idle; }
void mirrorSensorsSetCommunicationRecoveryEnabled(bool enabled) { recoveryEnabled = enabled; }
void requestStartApMode() { driverApStarted = true; }
void requestStartRecoveryApMode() { driverApStarted = true; }
esp_err_t mirrorSendMoveCommand(MirrorMoveCommand command, TickType_t) {
  if (failTransmit) return -1;
  if (moveMotors) motorStep(command);
  return ESP_OK;
}

void startCorrection(bool vertical, MirrorSensorSnapshot sensors, const StageTargets &targets,
                     bool leftLimit=false, bool rightLimit=false) {
  sensors.leftHorizontalValid=sensors.leftVerticalValid=true;
  sensors.rightHorizontalValid=sensors.rightVerticalValid=true;
  LeadStopLearningBatch learning{};
  for (bool left : {true,false}) {
    AxisProgress axis{};
    axis.stage=vertical ? MirrorControlStage::VerticalSettle : MirrorControlStage::HorizontalSettle;
    axis.limitReached=left ? leftLimit : rightLimit;
    CHECK(advanceMirror(left,axis,sensors,targets,learning));
  }
}

int main() {
 try {
  scenario = "correction strict thresholds";
  for (int sign : {-1,1}) {
    CHECK(correctionFrames(1500 + sign*FINAL_NO_CORRECTION_MV,1500)==0);
    CHECK(correctionFrames(1500 + sign*(FINAL_NO_CORRECTION_MV + 1),1500)==1);
    CHECK(correctionFrames(1500 + sign*FINAL_TWO_FRAME_THRESHOLD_MV,1500)==1);
    CHECK(correctionFrames(1500 + sign*(FINAL_TWO_FRAME_THRESHOLD_MV + 1),1500)==2);
  }
  scenario = "signed advance stop thresholds";
  const LeadStopOffset advance{20,35};
  CHECK(leadStopThreshold(1500,true,advance)==1480);
  CHECK(leadStopThreshold(1500,false,advance)==1535);
  CHECK(leadStopThreshold(10,true,advance)==-10);
  scenario = "single sample crossing, no reverse restart";
  AxisProgress axis{};
  updateAxisProgress(axis,true,1,1400,1500,MirrorMoveCommand::LeftMirrorUp);
  CHECK(axis.sendEnabled && !axis.done);
  updateAxisProgress(axis,true,2,1501,1500,MirrorMoveCommand::LeftMirrorDown);
  CHECK(axis.done && !axis.sendEnabled);
  updateAxisProgress(axis,true,3,1300,1500,MirrorMoveCommand::LeftMirrorUp);
  CHECK(axis.done && !axis.sendEnabled);

  scenario = "negative learned offset preserves first direction across original target";
  CHECK(leadStopLearningSaveEnabledSetting(true));
  CHECK(leadStopLearningBegin());
  // Create -30mV through the real learning API for all eight axis/direction items.
  for (int observation=0;observation<9;++observation) {
    LeadStopLearningBatch batch{};
    for (bool left : {false,true}) for (bool vertical : {false,true})
      for (bool increasing : {false,true})
        leadStopLearningObserve(batch,left,vertical,increasing,increasing ? 1400:2600,2000);
    CHECK(leadStopLearningCommit(batch));
  }
  for (bool left : {false,true}) for (bool vertical : {false,true})
    for (bool increasing : {false,true}) {
      CHECK(leadStopLearningAdjustment(left,vertical,increasing)==-30);
      const auto commandAt = [&](uint16_t mv) {
        return vertical ? verticalCommand(left,mv,2000):horizontalCommand(left,mv,2000);
      };
      AxisProgress negative{};
      const auto initial=commandAt(increasing ? 1000:3000);
      updateAxisProgress(negative,true,1,increasing ? 1000:3000,2000,initial);
      CHECK(negative.sendEnabled && negative.command==initial);
      const uint16_t pastOriginal=increasing ? 2010:1990;
      CHECK(commandAt(pastOriginal)!=initial);
      updateAxisProgress(negative,true,2,pastOriginal,2000,commandAt(pastOriginal));
      CHECK(negative.sendEnabled && !negative.done && negative.command==initial);
      updateAxisProgress(negative,false,3,pastOriginal,2000,commandAt(pastOriginal));
      CHECK(!negative.sendEnabled);
      updateAxisProgress(negative,true,4,pastOriginal,2000,commandAt(pastOriginal));
      CHECK(negative.sendEnabled && negative.command==initial);
      const uint16_t cutoff=increasing ? 2030:1970;
      updateAxisProgress(negative,true,5,cutoff,2000,commandAt(cutoff));
      CHECK(negative.done && !negative.sendEnabled);
      updateAxisProgress(negative,true,6,increasing ? 1900:2100,2000,initial);
      CHECK(negative.done && !negative.sendEnabled);
      resetAxisProgress(negative);
      const uint16_t newStart=increasing ? 3000:1000;
      updateAxisProgress(negative,true,7,newStart,2000,commandAt(newStart));
      CHECK(negative.sendEnabled && negative.command!=initial);
      CHECK(leadStopLearningAdjustment(left,vertical,increasing)==-30);
    }
  CHECK(leadStopLearningSaveEnabledSetting(false));
  CHECK(leadStopLearningBegin());

  reset("profile move preserves targets");
  run(12000,[](uint32_t t){if(t==3000)lever(MIRROR_SWITCH_PASSENGER);});
  CHECK(g_activeProfile==MirrorProfileId::Profile2);
  CHECK(near(actual,p2Normal));checkStoredTargets();noTargetWrites();

  reset("automatic reverse/restore never stores physical errors");
  run(14000,[](uint32_t t){
    if(t==1800)actual.leftHorizontalMv+=41;
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6500){actual.rightVerticalMv+=180;gear(GEAR_STATE_DRIVE);}
  });
  CHECK(near(actual,p1Normal));checkStoredTargets();noTargetWrites();
  CHECK(!g_controlState.timerRunning);
  for(const auto &key:FakeNvs::writes) CHECK(key.find("preR")==std::string::npos && key.find("restore")==std::string::npos);

  reset("normal five seconds exact four axis save");
  const MirrorPositionSet fine{1001,1502,1103,1604};
  run(8500,[&](uint32_t t){
    if(t==2000){actual=fine;manual(MirrorMoveCommand::LeftMirrorUp);}
    if(t==6980)CHECK(equal(g_profileMemories[0].normal,p1Normal));
    if(t==7040)CHECK(equal(g_profileMemories[0].normal,p1Normal));
    if(t==7540)CHECK(equal(g_profileMemories[0].normal,fine));
  });
  CHECK(equal(g_profileMemories[0].normal,fine));

  reset("Normal lever actions extend the save and retain the first profile");
  const MirrorPositionSet both{910,1502,1103,1434};
  run(15500,[&](uint32_t t) {
    if(t==2000){actual.leftHorizontalMv=both.leftHorizontalMv;manual(MirrorMoveCommand::LeftMirrorLeft);}
    if(t==6800)lever(MIRROR_SWITCH_PASSENGER);
    if(t==7200){actual=both;manual(MirrorMoveCommand::RightMirrorUp);}
    if(t==11800)lever(MIRROR_SWITCH_DRIVER_AUTO);
    if(t==12000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==15400)CHECK(FakeNvs::writes.empty());
  });
  CHECK(FakeNvs::writes.empty());
  // A new run supplies both post-timeout Idle samples.
  reset("Normal saves the two adjusted mirrors once and rearms only on a new lever action");
  run(23000,[&](uint32_t t) {
    if(t==2000){actual.leftHorizontalMv=both.leftHorizontalMv;manual(MirrorMoveCommand::LeftMirrorLeft);}
    if(t==6800)lever(MIRROR_SWITCH_PASSENGER);
    if(t==7200){actual=both;manual(MirrorMoveCommand::RightMirrorUp);}
    if(t==12540){CHECK(equal(g_profileMemories[0].normal,both));CHECK(g_activeProfile==MirrorProfileId::Profile1);}
    if(t==14000)lever(MIRROR_SWITCH_NEUTRAL);
    if(t==14200)lever(MIRROR_SWITCH_PASSENGER);
  });
  CHECK(FakeNvs::writes.size()==1 && FakeNvs::writes[0]=="mirrorPos:normal");
  CHECK(g_activeProfile==MirrorProfileId::Profile2 && equal(g_profileMemories[1].normal,p2Normal));

  reset("queued P2 selection becomes the R target");
  actual.leftHorizontalMv+=600;
  run(17000,[](uint32_t t) {
    if(t==900)lever(MIRROR_SWITCH_PASSENGER);
    if(t==1000)gear(GEAR_STATE_REVERSE);
  });
  CHECK(g_activeProfile==MirrorProfileId::Profile2 && near(actual,p2Reverse));
  checkStoredTargets();noTargetWrites();

  reset("3 confirmed CAN frames with fresh feedback and less than 10 mV finishes just one axis");
  AxisProgress limited{};
  const auto driveUp=MirrorMoveCommand::LeftMirrorUp;
  updateAxisProgress(limited,true,20,1100,1800,driveUp);
  for(uint32_t frame=1;frame<=3;++frame) {
    g_controlState.trackingFrames[0]=frame;
    g_controlState.sampleAtTx[0]=20+frame*2-1;
    updateAxisProgress(limited,true,20+frame*2-1,1102,1800,driveUp);
    CHECK(!limited.limitReached);
    updateAxisProgress(limited,true,20+frame*2,frame==2 ? 1109 : 1100,1800,driveUp);
    CHECK(limited.limitReached==(frame==3));
  }
  StageTargets correctionTarget{1500,1000,1600,1100};
  sensorInput.leftVerticalPositionSensorMv=1100;
  sensorInput.rightVerticalPositionSensorMv=1250;
  startCorrection(true,sensorInput,correctionTarget,limited.limitReached,false);
  CHECK(!g_controlState.leftFramesRemaining && g_controlState.rightFramesRemaining==2);

  reset("10 mV of movement clears consecutive limit confirmations");
  AxisProgress moving{};
  updateAxisProgress(moving,true,20,1100,1800,driveUp);
  for(uint32_t frame=1;frame<=3;++frame) {
    g_controlState.trackingFrames[0]=frame;
    g_controlState.sampleAtTx[0]=20+frame*2-1;
    updateAxisProgress(moving,true,20+frame*2,1100+5*frame,1800,driveUp);
  }
  CHECK(!moving.done && moving.sendEnabled);

  reset("normal adjustment cancelled by R, no entry resave");
  run(13000,[](uint32_t t){
    if(t==2000){actual.leftVerticalMv+=7;manual(MirrorMoveCommand::LeftMirrorUp);}
    if(t==3000)gear(GEAR_STATE_REVERSE);
    if(t==8000)gear(GEAR_STATE_DRIVE);
  });
  checkStoredTargets();noTargetWrites();CHECK(near(actual,p1Normal));

  reset("R explicit adjustment stores on PND only");
  const MirrorPositionSet adjusted{903,1207,1011,1313};
  run(13000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){CHECK(near(actual,p1Reverse));actual=adjusted;manual(MirrorMoveCommand::RightMirrorUp);}
    if(t==6400)CHECK(equal(g_profileMemories[0].reverse,p1Reverse));
    if(t==6500)gear(GEAR_STATE_DRIVE);
    if(t==6520)CHECK(equal(g_profileMemories[0].reverse,p1Reverse));
    if(t==6600)CHECK(equal(g_profileMemories[0].reverse,adjusted));
  });
  CHECK(equal(g_profileMemories[0].reverse,adjusted));CHECK(near(actual,p1Normal));

  reset("R manual cancellation holds until opposite gear without saving");
  uint32_t framesAtUserStop=0;
  run(13000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2400)manual(MirrorMoveCommand::LeftMirrorDown);
    if(t==2420){
      CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
      framesAtUserStop=g_controlState.sentFrameCount;
    }
    if(t==6000)CHECK(g_controlState.sentFrameCount==framesAtUserStop);
    if(t==7000)gear(GEAR_STATE_DRIVE);
  });checkStoredTargets();noTargetWrites();CHECK(near(actual,p1Normal));

  reset("R timeout never saves manual offset");
  run(18000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){actual.leftVerticalMv+=25;manual(MirrorMoveCommand::LeftMirrorUp);refreshGear=false;}
  });checkStoredTargets();noTargetWrites();

  reset("first Reverse requires explicit adjustment");
  FakeNvs::data["mirrorPos"].erase("reverse");
  run(9000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==4000){actual=p1Reverse;manual(MirrorMoveCommand::LeftMirrorDown);}
    if(t==4500)gear(GEAR_STATE_NEUTRAL);
  });CHECK(g_profileMemories[0].reverseValid);CHECK(equal(g_profileMemories[0].reverse,p1Reverse));

  reset("empty Normal requires five second user completion",false);
  run(11000,[](uint32_t t){
    if(t==2000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==4000){actual=p2Normal;manual(MirrorMoveCommand::LeftMirrorUp);}
  });CHECK(g_profileMemories[1].normalValid);CHECK(equal(g_profileMemories[1].normal,p2Normal));

  reset("reboot ignores old preR and returns saved Normal");
  MirrorPositionSet old{1800,2000,1800,2000};
  Preferences legacy;
  CHECK(legacy.begin("mirrorPos",false));
  CHECK(legacy.putBytes("preR",&old,sizeof(old))==sizeof(old));
  CHECK(legacy.putBool("restore",true)==1);
  legacy.end();
  actual=old;
  run(10000);CHECK(near(actual,p1Normal));checkStoredTargets();noTargetWrites();

  reset("bounded correction no feedback restart");
  actual.leftVerticalMv-=300;
  actual.rightVerticalMv-=300;
  bool disturbed=false;
  uint32_t budget=0, sentAtStart=0;
  run(9000,[&](uint32_t){
    if(!disturbed && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
      actual.leftVerticalMv+=250;actual.rightVerticalMv-=150;disturbed=true;
      sentAtStart=g_controlState.sentFrameCount;
    }
    if(g_controlState.correctionMode && g_controlState.stage==MirrorControlStage::VerticalSettle)
      budget=3;
  });
  CHECK(disturbed && budget==3);CHECK(g_controlState.sentFrameCount-sentAtStart==3);
  CHECK(actual.leftVerticalMv==p1Normal.leftVerticalMv+150);
  CHECK(actual.rightVerticalMv==p1Normal.rightVerticalMv-100);
  noTargetWrites();

  reset("P2 Reverse adjustment pins profile through restore");
  run(34000,[](uint32_t t){
    if(t==2000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==12000){CHECK(near(actual,p2Normal));gear(GEAR_STATE_REVERSE);}
    if(t==17000){CHECK(near(actual,p2Reverse));actual.rightVerticalMv+=9;manual(MirrorMoveCommand::RightMirrorUp);}
    if(t==17040)lever(MIRROR_SWITCH_DRIVER_AUTO);
    if(t==17400)gear(GEAR_STATE_PARK);
    if(t==17500){CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(g_profileMemories[1].reverse.rightVerticalMv==p2Reverse.rightVerticalMv+9);}
  });
  CHECK(g_profileMemories[0].reverse.rightVerticalMv==p1Reverse.rightVerticalMv);
  CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(near(actual,p2Normal));

  reset("Normal NVS failure keeps saved target");
  run(8500,[](uint32_t t){
    if(t==2000){actual.leftVerticalMv+=3;manual(MirrorMoveCommand::LeftMirrorUp);FakeNvs::failKey="mirrorPos:normal";}
  });
  CHECK(equal(g_profileMemories[0].normal,p1Normal));
  CHECK(g_controlState.stage==MirrorControlStage::Fault);

  reset("Reverse NVS failure blocks restore and keeps target");
  run(9000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){actual.leftVerticalMv+=3;manual(MirrorMoveCommand::LeftMirrorUp);FakeNvs::failKey="mirrorPos:reverse";}
    if(t==6400)gear(GEAR_STATE_DRIVE);
  });
  CHECK(equal(g_profileMemories[0].reverse,p1Reverse));
  CHECK(g_controlState.stage==MirrorControlStage::Fault);CHECK(!g_controlState.timerRunning);CHECK(sensorInput.mode==MirrorSensorMode::Idle);

  reset("invalid R sensor cancels user save");
  run(10000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){actual.leftVerticalMv+=3;manual(MirrorMoveCommand::LeftMirrorUp);}
    if(t==6100)rightStream=false;
    if(t==6600)gear(GEAR_STATE_NEUTRAL);
  });noTargetWrites();CHECK(equal(g_profileMemories[0].reverse,p1Reverse));

  reset("persistent correction transmit failure faults after one retry");
  actual.leftVerticalMv-=300;
  bool injected=false;
  run(7000,[&](uint32_t){
    if(!injected && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){actual.leftVerticalMv+=250;injected=true;failTransmit=true;}
  });
  CHECK(injected);CHECK(g_controlState.stage==MirrorControlStage::Fault);
  CHECK(!g_controlState.timerRunning);noTargetWrites();

  reset("no Active ACK prevents movement and stores nothing");
  actual.leftVerticalMv-=300; acceptActive=false;
  run(5000);CHECK(g_controlState.sentFrameCount==0);noTargetWrites();

  reset("boot R uses saved Reverse then Normal");
  actual.leftVerticalMv=1000;gear(GEAR_STATE_REVERSE);
  run(14000,[](uint32_t t){
    if(t==7000){CHECK(near(actual,p1Reverse));gear(GEAR_STATE_DRIVE);}
  });CHECK(near(actual,p1Normal));noTargetWrites();

  for (const auto profile : {MirrorProfileId::Profile1,MirrorProfileId::Profile2}) {
    for (const auto bootGear : {GEAR_STATE_REVERSE,GEAR_STATE_PARK,GEAR_STATE_NEUTRAL,GEAR_STATE_DRIVE}) {
      reset("boot current profile/gear from arbitrary interrupted position");
      actual={1300,1900,1350,1950};
      lever(profile==MirrorProfileId::Profile1 ? MIRROR_SWITCH_DRIVER_AUTO : MIRROR_SWITCH_PASSENGER);
      gear(bootGear);
      run(12000);
      const auto expected = bootGear==GEAR_STATE_REVERSE
        ? (profile==MirrorProfileId::Profile1 ? p1Reverse:p2Reverse)
        : (profile==MirrorProfileId::Profile1 ? p1Normal:p2Normal);
      CHECK(g_activeProfile==profile);CHECK(near(actual,expected));noTargetWrites();
    }
  }
  reset("obsolete recovery marker without preR cannot block startup");
  Preferences obsolete;
  CHECK(obsolete.begin("mirrorPos",false));CHECK(obsolete.putBool("restore",true)==1);obsolete.end();
  actual.leftVerticalMv-=300;
  run(7000);CHECK(near(actual,p1Normal));noTargetWrites();

  reset("R boot needs only saved Reverse, no Normal or recovery reference");
  FakeNvs::data["mirrorPos"].erase("normal");
  gear(GEAR_STATE_REVERSE);
  run(8000);CHECK(near(actual,p1Reverse));CHECK(!g_profileMemories[0].normalValid);noTargetWrites();

  reset("missing gear at boot waits before target sync");
  actual.leftVerticalMv-=300;canInput.gearValid=false;
  run(9000,[](uint32_t t){
    if(t==2500){CHECK(g_controlState.sentFrameCount==0);gear(GEAR_STATE_REVERSE);}
  });CHECK(near(actual,p1Reverse));noTargetWrites();

  reset("AUTO OFF boot waits for actual profile selection");
  actual.leftVerticalMv-=300;lever(MIRROR_SWITCH_NEUTRAL);
  run(16000,[](uint32_t t){
    if(t==2500){CHECK(g_controlState.sentFrameCount==0);lever(MIRROR_SWITCH_PASSENGER);gear(GEAR_STATE_REVERSE);}
  });CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(near(actual,p2Reverse));noTargetWrites();

  reset("rapid R D R D uses saved targets without old position");
  run(13000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2500)gear(GEAR_STATE_DRIVE);
    if(t==3000)gear(GEAR_STATE_REVERSE);
    if(t==3500)gear(GEAR_STATE_DRIVE);
  });CHECK(near(actual,p1Normal));noTargetWrites();

  for (const auto exitGear : {GEAR_STATE_DRIVE,GEAR_STATE_PARK,GEAR_STATE_NEUTRAL}) {
    reset("R manual last P2 selection never switches P1 after return");
    const MirrorPositionSet adjustedAll{905,1207,1011,1313};
    run(16000,[&](uint32_t t){
      if(t==2000)gear(GEAR_STATE_REVERSE);
      if(t==6000){actual=adjustedAll;manual(MirrorMoveCommand::RightMirrorUp);}
      if(t==6040)lever(MIRROR_SWITCH_PASSENGER);
      if(t==6400)gear(exitGear);
      if(t==6420)CHECK(equal(g_profileMemories[0].reverse,p1Reverse));
      if(t==6500)CHECK(equal(g_profileMemories[0].reverse,adjustedAll));
      if(t==11000){CHECK(g_activeProfile==MirrorProfileId::Profile1);CHECK(near(actual,p1Normal));}
    });
    CHECK(g_activeProfile==MirrorProfileId::Profile1);CHECK(near(actual,p1Normal));
    CHECK(equal(g_profileMemories[0].reverse,adjustedAll));
    CHECK(equal(g_profileMemories[1].reverse,p2Reverse));
  }

  reset("R manual lever guard rearms only on a new different position");
  run(25000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){actual.rightVerticalMv+=7;manual(MirrorMoveCommand::RightMirrorUp);}
    if(t==6040)lever(MIRROR_SWITCH_PASSENGER);
    if(t==6400)gear(GEAR_STATE_DRIVE);
    if(t==12000){CHECK(g_activeProfile==MirrorProfileId::Profile1);CHECK(near(actual,p1Normal));lever(MIRROR_SWITCH_DRIVER_AUTO);}
    if(t==12400)lever(MIRROR_SWITCH_PASSENGER);
  });CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(near(actual,p2Normal));

  reset("R user ends at neutral returns before AUTO OFF");
  run(15000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000){actual.leftVerticalMv+=7;manual(MirrorMoveCommand::LeftMirrorUp);}
    if(t==6200)lever(MIRROR_SWITCH_NEUTRAL);
    if(t==6400)gear(GEAR_STATE_DRIVE);
  });CHECK(g_activeProfile==MirrorProfileId::Profile1);CHECK(near(actual,p1Normal));
  CHECK(!g_controlState.automationEnabled);

  reset("R without manual adjustment accepts immediate profile choice");
  run(25000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==6020)CHECK(g_activeProfile==MirrorProfileId::Profile2);
    if(t==6400)gear(GEAR_STATE_DRIVE);
  });CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(near(actual,p2Normal));noTargetWrites();

  reset("unknown gear pauses R then resumes same descent");
  uint32_t sentDuringUnknown=0;
  run(12000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2500)gear(0xFF);
    if(t==2600){CHECK(!g_controlState.timerRunning);sentDuringUnknown=g_controlState.sentFrameCount;}
    if(t==3200){CHECK(g_controlState.sentFrameCount==sentDuringUnknown);gear(GEAR_STATE_REVERSE);}
  });CHECK(near(actual,p1Reverse));CHECK(g_controlState.stage==MirrorControlStage::Complete);noTargetWrites();

  reset("new profile action with restored gear replaces the interrupted Normal move");
  actual=p2Normal;
  run(18000,[](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==2000){lever(MIRROR_SWITCH_PASSENGER);gear(GEAR_STATE_DRIVE);}
    if(t==2020)CHECK(g_activeProfile==MirrorProfileId::Profile2);
  });CHECK(g_activeProfile==MirrorProfileId::Profile2);CHECK(near(actual,p2Normal));noTargetWrites();

  reset("unknown gear pauses Normal return then resumes");
  run(14000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6000)gear(GEAR_STATE_DRIVE);
    if(t==6500)gear(0xFF);
    if(t==7200)gear(GEAR_STATE_NEUTRAL);
  });CHECK(near(actual,p1Normal));CHECK(g_controlState.stage==MirrorControlStage::Complete);noTargetWrites();

  reset("unknown during descent then PND selects Normal instead of resuming R");
  run(10000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2500)gear(0xFF);
    if(t==3200)gear(GEAR_STATE_PARK);
  });CHECK(near(actual,p1Normal));noTargetWrites();

  reset("unknown during Normal then R selects Reverse");
  actual=p2Normal;
  run(12000,[](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==1800)gear(GEAR_STATE_REVERSE);
  });CHECK(near(actual,p1Reverse));noTargetWrites();

  reset("unknown after R complete never restarts descent or changes manual position");
  uint32_t sentAtComplete=0;
  run(10000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==6500){CHECK(near(actual,p1Reverse));actual.leftVerticalMv+=25;manual(MirrorMoveCommand::LeftMirrorUp);sentAtComplete=g_controlState.sentFrameCount;}
    if(t==6800)gear(0xFF);
    if(t==7400)gear(GEAR_STATE_REVERSE);
  });CHECK(g_controlState.sentFrameCount==sentAtComplete);
  CHECK(actual.leftVerticalMv==p1Reverse.leftVerticalMv+25);noTargetWrites();

  reset("unknown during preparation preserves waiting R request");
  run(9000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2020)gear(0xFF);
    if(t==2400)gear(GEAR_STATE_REVERSE);
  });CHECK(near(actual,p1Reverse));noTargetWrites();

  reset("unknown during correction drops pending pulses and recalculates from fresh sensors");
  actual.leftVerticalMv-=300;
  bool correctionInjected=false, pausedCorrection=false;
  uint32_t correctionBase=0,correctionPauseAt=0;
  run(9000,[&](uint32_t t){
    if(!correctionInjected && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
      actual.leftVerticalMv+=250;actual.rightVerticalMv-=150;correctionInjected=true;
      correctionBase=g_controlState.sentFrameCount;
    }
    if(!pausedCorrection && g_controlState.correctionMode &&
       g_controlState.sentFrameCount>correctionBase){gear(0xFF);pausedCorrection=true;correctionPauseAt=t;}
    if(pausedCorrection && t==correctionPauseAt+20){
      CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
      CHECK(!g_controlState.leftFramesRemaining && !g_controlState.rightFramesRemaining);
    }
    if(pausedCorrection && t==4000)gear(GEAR_STATE_DRIVE);
  });CHECK(correctionInjected && pausedCorrection);
  CHECK(near(actual,p1Normal));CHECK(g_controlState.stage==MirrorControlStage::Complete);noTargetWrites();

  reset("failed CAN submissions during unknown gear recovery do not count toward the axis limit");
  failTransmit=true;actual.leftVerticalMv-=300;
  run(15000,[](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==11500)gear(GEAR_STATE_DRIVE);
  });CHECK(g_controlState.stage==MirrorControlStage::Fault);CHECK(!g_controlState.timerRunning);noTargetWrites();

  reset("unknown timeout enters Idle and fresh same Normal gear restarts without an edge");
  actual.leftVerticalMv-=300;
  uint32_t gearTimeoutFrames=0;
  run(19000,[&](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==13000){
      CHECK(g_controlState.stage==MirrorControlStage::Idle);
      CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
      gearTimeoutFrames=g_controlState.sentFrameCount;
      // A stale recognized value must not restart the movement.
      refreshGear=false;canInput.gearState=GEAR_STATE_DRIVE;canInput.gearLastMs=clockMs-6000;
    }
    if(t==14000){
      CHECK(sensorInput.mode==MirrorSensorMode::Idle);
      CHECK(g_controlState.sentFrameCount==gearTimeoutFrames);
      refreshGear=true;gear(GEAR_STATE_DRIVE);
      actual.leftVerticalMv=1200;
    }
    if(t==14020)CHECK(g_controlState.sentFrameCount==gearTimeoutFrames);
  });
  CHECK(near(actual,p1Normal));CHECK(g_controlState.stage==MirrorControlStage::Complete);
  CHECK(sensorInput.mode==MirrorSensorMode::Idle);noTargetWrites();

  reset("unknown timeout preserves reverse profile and recovers even with lever neutral");
  run(25000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2500)gear(0xFF);
    if(t==4000)lever(MIRROR_SWITCH_NEUTRAL);
    if(t==15000){
      CHECK(g_controlState.stage==MirrorControlStage::Idle);
      CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
      CHECK(g_activeProfile==MirrorProfileId::Profile1);
      gearTimeoutFrames=g_controlState.sentFrameCount;
    }
    if(t==16000)gear(GEAR_STATE_REVERSE);
    if(t==16020)CHECK(g_controlState.sentFrameCount==gearTimeoutFrames);
    if(t==21000){CHECK(near(actual,p1Normal));gear(GEAR_STATE_DRIVE);}
  });
  CHECK(near(actual,p1Normal));CHECK(g_controlState.stage==MirrorControlStage::Complete);
  CHECK(sensorInput.mode==MirrorSensorMode::Idle);noTargetWrites();

  reset("unknown timeout reverse to Normal recovers before queued profile switch");
  run(26000,[](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(t==2500)gear(0xFF);
    if(t==4000)lever(MIRROR_SWITCH_PASSENGER);
    if(t==15000){CHECK(sensorInput.mode==MirrorSensorMode::Idle);gear(GEAR_STATE_PARK);}
    if(t==15100)CHECK(g_activeProfile==MirrorProfileId::Profile1);
  });
  CHECK(g_activeProfile==MirrorProfileId::Profile2 && near(actual,p2Normal));noTargetWrites();

  reset("unknown recovery requires new Active ACK and does not auto retry general Fault");
  actual.leftVerticalMv-=300;
  run(20000,[&](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==13000){
      CHECK(sensorInput.mode==MirrorSensorMode::Idle);
      gearTimeoutFrames=g_controlState.sentFrameCount;
      acceptActive=false;gear(GEAR_STATE_DRIVE);
    }
    if(t==15000)CHECK(g_controlState.stage==MirrorControlStage::Fault);
  });
  CHECK(g_controlState.stage==MirrorControlStage::Fault);
  CHECK(g_controlState.sentFrameCount==gearTimeoutFrames);
  CHECK(sensorInput.mode==MirrorSensorMode::Idle);noTargetWrites();

  reset("recovered movement retains its ordinary motor timeout without repeated retry");
  actual.leftVerticalMv-=300;
  run(30000,[](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==13000){failTransmit=true;gear(GEAR_STATE_DRIVE);}
    if(t==26000)CHECK(g_controlState.stage==MirrorControlStage::Fault);
  });
  CHECK(g_controlState.stage==MirrorControlStage::Fault);
  CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
  noTargetWrites();

  reset("gear timeout recovery does not commit lead-stop learning");
  CHECK(leadStopLearningSaveEnabledSetting(true));
  actual.leftVerticalMv-=300;
  bool recoveryLearningInjected=false;
  run(20000,[&](uint32_t t){
    if(t==1000)gear(0xFF);
    if(t==13000)gear(GEAR_STATE_DRIVE);
    if(t>13000 && !recoveryLearningInjected &&
       g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
      actual.leftVerticalMv+=600;recoveryLearningInjected=true;
    }
  });
  CHECK(recoveryLearningInjected && g_controlState.stage==MirrorControlStage::Complete);
  CHECK(FakeNvs::writes.empty());

  for (const auto settleStage : {MirrorControlStage::VerticalSettle,
                                 MirrorControlStage::HorizontalSettle}) {
    reset("settling radio silence recovers once with a new Active handshake");
    bool lost=false,restored=false;
    uint32_t lossAt=0,sequenceAtFault=0;
    run(12000,[&](uint32_t t){
      if(t==2000)gear(GEAR_STATE_REVERSE);
      if(!lost && t>2000 && g_controlState.stage==settleStage &&
         !g_controlState.correctionMode) {
        lost=true;lossAt=t;rightStream=false;
      }
      if(lost && !restored && t-lossAt>=600) {
        CHECK(g_controlState.stage==MirrorControlStage::Fault);
        CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
        sequenceAtFault=sensorInput.rightCommandSequence;
        restored=true;rightStream=true;
      }
    });
    CHECK(lost && restored && near(actual,p1Reverse));
    CHECK(g_controlState.stage==MirrorControlStage::Complete);
    CHECK(sensorInput.rightCommandSequence>sequenceAtFault);
    noTargetWrites();

    reset("fresh packets reporting an invalid sensor do not arm radio recovery");
    lost=restored=false;lossAt=0;
    run(12000,[&](uint32_t t){
      if(t==2000)gear(GEAR_STATE_REVERSE);
      if(!lost && t>2000 && g_controlState.stage==settleStage &&
         !g_controlState.correctionMode) {
        lost=true;lossAt=t;rightStream=false;
      }
      if(lost && !restored) {
        sensorInput.rightHorizontalValid=sensorInput.rightVerticalValid=false;
        sensorInput.rightLastMs=clockMs;++sensorInput.rightPacketCount;
        if(t-lossAt>=600) {restored=true;rightStream=true;}
      }
    });
    CHECK(lost && restored && g_controlState.stage==MirrorControlStage::Fault);
    CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
    noTargetWrites();
  }

  reset("second settling communication failure does not repeat automatic recovery");
  unsigned settlingLosses=0;
  bool awaitingRestore=false;
  uint32_t settlingLossAt=0;
  run(14000,[&](uint32_t t){
    if(t==2000)gear(GEAR_STATE_REVERSE);
    if(settlingLosses<2 && !awaitingRestore && t>2000 &&
       g_controlState.stage==MirrorControlStage::VerticalSettle &&
       !g_controlState.correctionMode) {
      ++settlingLosses;settlingLossAt=t;awaitingRestore=true;rightStream=false;
    }
    if(awaitingRestore && t-settlingLossAt>=600) {
      CHECK(g_controlState.stage==MirrorControlStage::Fault);
      awaitingRestore=false;rightStream=true;
    }
  });
  CHECK(settlingLosses==2 && g_controlState.stage==MirrorControlStage::Fault);
  CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
  noTargetWrites();

  for(bool alsoLoseRight : {false,true}) {
    reset("invalid local sensor remains a general Fault even with radio silence");
    bool lost=false,restored=false;
    uint32_t lossAt=0;
    run(12000,[&](uint32_t t){
      if(t==2000)gear(GEAR_STATE_REVERSE);
      if(!lost && t>2000 && g_controlState.stage==MirrorControlStage::VerticalSettle &&
         !g_controlState.correctionMode) {
        lost=true;lossAt=t;leftStream=false;
        sensorInput.leftHorizontalValid=sensorInput.leftVerticalValid=false;
        if(alsoLoseRight)rightStream=false;
      }
      if(lost && !restored && t-lossAt>=600) {
        restored=true;leftStream=rightStream=true;
      }
    });
    CHECK(lost && restored && g_controlState.stage==MirrorControlStage::Fault);
    CHECK(!g_controlState.timerRunning && sensorInput.mode==MirrorSensorMode::Idle);
    noTargetWrites();
  }

  for(const auto profile : {MirrorProfileId::Profile1,MirrorProfileId::Profile2}) {
    for(bool reverseSetup : {false,true}) {
      reset("manual input after failed setup must not create a profile");
      const char *ns=profile==MirrorProfileId::Profile1?"mirrorPos":"mirrorPos2";
      FakeNvs::data[ns].erase(reverseSetup?"reverse":"normal");
      lever(profile==MirrorProfileId::Profile1?MIRROR_SWITCH_DRIVER_AUTO:MIRROR_SWITCH_PASSENGER);
      if(reverseSetup)gear(GEAR_STATE_REVERSE);
      acceptActive=false;rightStream=false;
      uint32_t recoverySequence=0;
      run(13000,[&](uint32_t t){
        if(t==1500){
          CHECK(g_controlState.stage==MirrorControlStage::Fault);
          CHECK(sensorInput.mode==MirrorSensorMode::Idle);
          recoverySequence=sensorInput.rightCommandSequence;
          manual(MirrorMoveCommand::LeftMirrorUp); // Emergency input cancels the pending retry.
        }
        if(t==3000){acceptActive=true;rightStream=true;}
        if(t==5000){
          CHECK(g_controlState.stage==MirrorControlStage::Fault);
          CHECK(!g_controlState.timerRunning && g_controlState.sentFrameCount==0);
          noTargetWrites();
          CHECK(sensorInput.rightCommandSequence>=recoverySequence);
          CHECK(!positionMemory().reverseValid || !reverseSetup);
          CHECK(!positionMemory().normalValid || reverseSetup);
        }
        if(t==6000){
          manual(MirrorMoveCommand::LeftMirrorUp);
          actual.leftVerticalMv+=100;
        }
        if(reverseSetup && t==8000){
          CHECK(!positionMemory().reverseValid);
          gear(GEAR_STATE_DRIVE);
        }
        if(!reverseSetup && t==10000)CHECK(!positionMemory().normalValid);
      });
      CHECK(!(reverseSetup ? positionMemory().reverseValid : positionMemory().normalValid));
      noTargetWrites();
    }
  }

  for(bool reverseSetup : {false,true}) {
    reset("empty-profile recovery waits for a new local Active sample");
    FakeNvs::data.clear();acceptActive=false;rightStream=false;
    if(reverseSetup)gear(GEAR_STATE_REVERSE);
    run(15000,[&](uint32_t t){
      if(t==3000){acceptActive=true;rightStream=true;leftStream=false;}
      if(t==5000){
        CHECK(g_controlState.stage==MirrorControlStage::Fault);
        CHECK(sensorInput.mode==MirrorSensorMode::Active && !g_controlState.timerRunning);
        manual(MirrorMoveCommand::LeftMirrorUp); // Input during preparation is consumed.
      }
      if(t==6000)leftStream=true;
      if(t==7000){
        CHECK(g_controlState.stage==MirrorControlStage::Idle);
        noTargetWrites(); CHECK(g_controlState.sentFrameCount==0);
      }
      if(t==8000){
        manual(MirrorMoveCommand::LeftMirrorUp);actual.leftVerticalMv+=100;
      }
      if(reverseSetup && t==10000)gear(GEAR_STATE_DRIVE);
    });
    noTargetWrites();
    CHECK(g_controlState.sentFrameCount==0);
    CHECK(!(reverseSetup ? positionMemory().reverseValid : positionMemory().normalValid));

    reset("failed empty-profile ACK cannot be cleared by manual input");
    FakeNvs::data.clear();acceptActive=false;rightStream=false;
    if(reverseSetup)gear(GEAR_STATE_REVERSE);
    uint32_t failedRecoverySequence=0;
    run(14000,[&](uint32_t t){
      if(t==3000)rightStream=true; // Valid samples, but the second Active ACK still fails.
      if(t==5000){
        CHECK(g_controlState.stage==MirrorControlStage::Fault);
        CHECK(sensorInput.mode==MirrorSensorMode::Idle);
        failedRecoverySequence=sensorInput.rightCommandSequence;acceptActive=true;
      }
      if(t==6000)manual(MirrorMoveCommand::LeftMirrorUp);
    });
    CHECK(g_controlState.stage==MirrorControlStage::Fault);
    CHECK(sensorInput.rightCommandSequence==failedRecoverySequence);
    CHECK(!g_controlState.timerRunning);
    noTargetWrites();
    CHECK(!(reverseSetup ? positionMemory().reverseValid : positionMemory().normalValid));
  }

  reset("invalid remote reports cannot unlock empty-profile setup");
  FakeNvs::data.clear();acceptActive=false;rightStream=false;
  run(10000,[&](uint32_t t){
    if(t>=3000 && t<6000) {
      sensorInput.rightHorizontalValid=sensorInput.rightVerticalValid=false;
      sensorInput.rightLastMs=clockMs;++sensorInput.rightPacketCount;
    }
    if(t==5000){
      CHECK(g_controlState.stage==MirrorControlStage::Fault);
      CHECK(sensorInput.mode==MirrorSensorMode::Idle);
    }
    if(t==6000){acceptActive=true;rightStream=true;}
  });
  CHECK(g_controlState.stage==MirrorControlStage::Idle);
  noTargetWrites(); CHECK(g_controlState.sentFrameCount==0);

  // Learning uses pre-correction voltage, persists only when the whole move
  // completes, shares records across P1/P2, and survives ignition cycles.
  auto retainedLearningData=FakeNvs::data;
  for(int cycle=0;cycle<3;++cycle) {
    reset("learning commits pre-correction outcomes across boots and profiles");
    if(cycle==0) CHECK(leadStopLearningSaveEnabledSetting(true));
    else FakeNvs::data=retainedLearningData;
    const bool second=cycle==1;
    actual=second ? p2Normal:p1Normal;
    actual.leftVerticalMv-=300;
    lever(second ? MIRROR_SWITCH_PASSENGER:MIRROR_SWITCH_DRIVER_AUTO);
    bool injectedLearningError=false, sawPreCommit=false;
    run(8000,[&](uint32_t){
      if(!injectedLearningError && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
        actual.leftVerticalMv+=600;injectedLearningError=true;
      }
      if(g_controlState.stage==MirrorControlStage::HorizontalSettle){
        CHECK(leadStopLearningAdjustment(true,true,true)==0);sawPreCommit=true;
      }
    });
    CHECK(injectedLearningError && sawPreCommit);
    CHECK(leadStopLearningAdjustment(true,true,true)==(cycle==2 ? 10:0));
    CHECK(FakeNvs::data["mirrorLead"].count("lvi")==1);
    // The correction reduced final overshoot to 500mV; the original 600mV
    // still counted, demonstrating that learning samples before correction.
    CHECK(actual.leftVerticalMv==(second ? p2Normal.leftVerticalMv:p1Normal.leftVerticalMv)+500);
    noTargetWrites();retainedLearningData=FakeNvs::data;
  }
  AxisProgress learnedAxis;
  updateAxisProgress(learnedAxis,true,1,1495,1500,MirrorMoveCommand::LeftMirrorUp);
  CHECK(learnedAxis.done && !learnedAxis.sendEnabled); // base 0 + learned 10 -> 1490
  CHECK(leadStopLearningSaveEnabledSetting(false));
  CHECK(leadStopLearningBegin());
  AxisProgress baseAxis;
  updateAxisProgress(baseAxis,true,1,1495,1500,MirrorMoveCommand::LeftMirrorUp);
  CHECK(!baseAxis.done && baseAxis.sendEnabled); // OFF applies base 0 only
  CHECK(leadStopThreshold(1500,true,LeadStopOffset{20,35},10)==1470);
  CHECK(leadStopThreshold(1500,false,LeadStopOffset{20,35},-10)==1525);

  reset("learning RAM observation is lost if power ends before full completion");
  CHECK(leadStopLearningSaveEnabledSetting(true));
  actual.leftVerticalMv-=300; actual.leftHorizontalMv-=1000;
  bool partialObservation=false;
  run(4000,[&](uint32_t){
    if(!partialObservation && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
      actual.leftVerticalMv+=600;partialObservation=true;
    }
  });
  CHECK(partialObservation);CHECK(g_controlState.stage!=MirrorControlStage::Complete);
  CHECK(FakeNvs::data.count("mirrorLead")==0);noTargetWrites();

  reset("unknown gear disqualifies learning without changing resumed motion");
  CHECK(leadStopLearningSaveEnabledSetting(true));
  actual.leftVerticalMv-=300;
  bool interruptedLearning=false;
  run(9000,[&](uint32_t t){
    if(!interruptedLearning && g_controlState.stage==MirrorControlStage::VerticalSettle && !g_controlState.correctionMode){
      actual.leftVerticalMv+=600;gear(0xFF);interruptedLearning=true;
    }
    if(interruptedLearning && t==4000)gear(GEAR_STATE_DRIVE);
  });CHECK(interruptedLearning);CHECK(g_controlState.stage==MirrorControlStage::Complete);
  CHECK(FakeNvs::data.count("mirrorLead")==0);noTargetWrites();

  reset("stored tuning drives actual control timer and correction policy");
  auto tuned=mirrorTuningDefaults();
  tuned.slotMs=180; tuned.initialSettleMs=360; tuned.correctionSettleMs=75;
  tuned.noCorrectionMv=80; tuned.twoFrameMv=160;
  tuned.leadStop[0][1].increasingMv=100;
  CHECK(mirrorTuningSave(tuned) && mirrorTuningBegin());
  CHECK(mirrorControlBegin() && mockAlarmIntervalUs==180000);
  CHECK(correctionFrames(1580,1500)==0 && correctionFrames(1581,1500)==1);
  CHECK(correctionFrames(1660,1500)==1 && correctionFrames(1661,1500)==2);
  AxisProgress tunedAxis;
  updateAxisProgress(tunedAxis,true,1,1410,1500,MirrorMoveCommand::LeftMirrorUp);
  CHECK(tunedAxis.done && !tunedAxis.sendEnabled);
  g_controlState.leftFramesRemaining=g_controlState.rightFramesRemaining=0;
  g_controlState.sideCorrectionTxMs[0]=clockMs-74;
  tunedAxis.stage=MirrorControlStage::VerticalSettle; tunedAxis.correcting=true;
  sensorInput.leftVerticalValid=sensorInput.leftHorizontalValid=true;
  sensorInput.rightVerticalValid=sensorInput.rightHorizontalValid=true;
  LeadStopLearningBatch testLearning{};
  CHECK(advanceMirror(true,tunedAxis,sensorInput,{},testLearning) && tunedAxis.correcting);
  ++clockMs; CHECK(advanceMirror(true,tunedAxis,sensorInput,{},testLearning) && tunedAxis.stage==MirrorControlStage::HorizontalMove);
  std::cout<<"All user-offset/one-shot correction and saved-tuning integration tests passed\n";
  return 0;
 }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
