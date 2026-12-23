// Exercise the actual TX-slot budget and the exclusive control-loop branch.
#define HOST_AUTO_NOTIFY_TEST
#define main existingProfileTests
// The reused fixture's main relies on main's implicit return 0.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "../host_profiles/profiles_test.cpp"
#pragma GCC diagnostic pop
#undef main
#include <vector>

namespace {
unsigned autoServices=0,autoFrames=0;
bool secondBurst=false;
std::vector<uint32_t> notifications;
size_t notificationIndex=0;
std::vector<MirrorMoveCommand> pairCommands;
std::vector<int64_t> pairTimes;
void observePair(MirrorMoveCommand command,int rc,int64_t at) {
  CHECK(rc==ESP_OK);pairCommands.push_back(command);pairTimes.push_back(at);
}
void observeTx(MirrorMoveCommand command,int result,int64_t atUs) {
  CHECK(result==ESP_OK);
  CHECK(atUs==static_cast<int64_t>(millis())*1000);
  CHECK(command==(secondBurst?MirrorMoveCommand::RightMirrorRight:MirrorMoveCommand::LeftMirrorDown));
  ++autoFrames;
}
void exclusiveService(const CanRxSnapshot &,const MirrorSensorSnapshot &,int64_t) {
  ++autoServices;
  if(autoServices==1)mirrorAutoTuneDrive(MirrorMoveCommand::LeftMirrorDown,5);
  if(clockMs-startedMs==2000) {
    CHECK(autoFrames==5);
    mirrorAutoTuneStop();secondBurst=true;
    mirrorAutoTuneDrive(MirrorMoveCommand::RightMirrorRight,1);
  }
  if(clockMs-startedMs==3500) {
    CHECK(autoFrames==6);mirrorAutoTuneStop();
  }
}
}
uint32_t hostAutoTakeNotification() {
  if(notificationIndex==notifications.size())throw EndRun{};
  const auto n=notifications[notificationIndex++];clockMs+=n*mirrorTuning().slotMs;return n;
}
int main() {
  try {
    reset("measured polarity: all eight commands and correction directions");
    const MirrorMoveCommand up[]={MirrorMoveCommand::RightMirrorUp,MirrorMoveCommand::LeftMirrorUp};
    const MirrorMoveCommand down[]={MirrorMoveCommand::RightMirrorDown,MirrorMoveCommand::LeftMirrorDown};
    const MirrorMoveCommand right[]={MirrorMoveCommand::RightMirrorRight,MirrorMoveCommand::LeftMirrorRight};
    const MirrorMoveCommand leftward[]={MirrorMoveCommand::RightMirrorLeft,MirrorMoveCommand::LeftMirrorLeft};
    CHECK(mirrorTuningBegin());
    for(bool left:{false,true})for(bool vertical:{false,true})for(bool increasing:{false,true}) {
      const bool positive=left?increasing:!increasing;
      const auto expected=vertical?(positive?up[left]:down[left]):(positive?right[left]:leftward[left]);
      const uint16_t current=increasing?1200:1800;
      const auto chosen=vertical?verticalCommand(left,current,1500):horizontalCommand(left,current,1500);
      CHECK(chosen==expected);
      CHECK(mirrorCommandIncreasesVoltage(expected)==increasing);
      const auto before=actual;
      motorStep(chosen);
      const auto oldMv=left?(vertical?before.leftVerticalMv:before.leftHorizontalMv)
                           :(vertical?before.rightVerticalMv:before.rightHorizontalMv);
      const auto newMv=left?(vertical?actual.leftVerticalMv:actual.leftHorizontalMv)
                           :(vertical?actual.rightVerticalMv:actual.rightHorizontalMv);
      CHECK(increasing?newMv>oldMv:newMv<oldMv);
      MirrorSensorSnapshot sensors{};
      sensors.leftHorizontalPositionSensorMv=sensors.leftVerticalPositionSensorMv=current;
      sensors.rightHorizontalPositionSensorMv=sensors.rightVerticalPositionSensorMv=current;
      const StageTargets targets{1500,1500,1500,1500};
      startCorrection(vertical,sensors,targets);
      CHECK((left?g_controlState.leftCommand:g_controlState.rightCommand)==expected);
      CHECK(g_controlState.leftFramesRemaining==2 && g_controlState.rightFramesRemaining==2);
    }
    reset("left horizontal can move while right vertical is still tracking");
    bool mixedAxes = false;
    run(11000,[&](uint32_t t){
      if(t==2000) {
        actual.leftVerticalMv=p1Reverse.leftVerticalMv;
        actual.rightVerticalMv=p1Reverse.rightVerticalMv+1900;
        gear(GEAR_STATE_REVERSE);
      }
      if(g_controlState.leftFrameEnabled && g_controlState.rightFrameEnabled &&
         g_controlState.leftCommand==MirrorMoveCommand::LeftMirrorLeft &&
         g_controlState.rightCommand==MirrorMoveCommand::RightMirrorUp) mixedAxes=true;
    });
    CHECK(mixedAxes && near(actual,p1Reverse) && !g_controlState.timerRunning);
    reset("passenger reversed polarity reaches vertical then horizontal in R and D");
    run(10000,[](uint32_t t){
      if(t==2000)gear(GEAR_STATE_REVERSE);
      if(t==5500){CHECK(near(actual,p1Reverse));CHECK(g_controlState.stage==MirrorControlStage::Complete);gear(GEAR_STATE_DRIVE);}
    });
    CHECK(near(actual,p1Normal) && g_controlState.stage==MirrorControlStage::Complete);
    CHECK(!g_controlState.timerRunning);
    checkStoredTargets();noTargetWrites();
    reset("initial tracking skip boundaries and negative learning");
    CHECK(mirrorTuningBegin());
    CHECK(mirrorTuning().initialSkipMv==mirrorTuningDefaults().initialSkipMv);
    g_enabled=true;
    g_records[itemIndex(true,true,false)].adjustmentMv=-50;
    AxisProgress exact{};
    updateAxisProgress(exact,true,1,1500,1500,MirrorMoveCommand::LeftMirrorDown);
    CHECK(exact.done && !exact.sendEnabled && !exact.learningEligible);
    auto tuned=mirrorTuningDefaults();tuned.initialSkipMv=45;
    CHECK(mirrorTuningSave(tuned) && mirrorTuningBegin());
    for(int sign:{-1,1}) {
      for(int error:{0,44,45,46}) {
        AxisProgress axis{};
        const uint16_t current=1500+sign*error;
        updateAxisProgress(axis,true,1,current,1500,verticalCommand(true,current,1500));
        CHECK(axis.initialTrackingSkipped==(error<=45));
        CHECK(axis.learningEligible==(error>45));
        if(error<=45) {
          CHECK(axis.done && !axis.sendEnabled);
          updateAxisProgress(axis,false,1,current,1500,MirrorMoveCommand::LeftMirrorDown);
          updateAxisProgress(axis,true,2,1400,1500,MirrorMoveCommand::LeftMirrorUp);
          CHECK(axis.done && !axis.sendEnabled && !axis.learningEligible);
        } else CHECK(axis.sendEnabled && !axis.done);
      }
    }
    // Full production flow: a skipped horizontal axis still gets one-shot correction.
    tuned.initialSkipMv=250;tuned.noCorrectionMv=25;tuned.twoFrameMv=250;
    CHECK(mirrorTuningSave(tuned) && mirrorTuningBegin());
    actual.leftHorizontalMv=1200;
    run(5000);
    CHECK(g_controlState.stage==MirrorControlStage::Complete);
    CHECK(g_controlState.sentFrameCount==1 && actual.leftHorizontalMv==1150);
    CHECK(actual.leftVerticalMv==p1Normal.leftVerticalMv);
    CHECK(!g_controlState.timerRunning);
    reset("automatic calibration exclusively owns the controller");
    gear(GEAR_STATE_PARK);
    const auto stored=FakeNvs::data;
    autoTuneControlService()=exclusiveService;
    autoTuneTxSink()=observeTx;
    run(4000,[](uint32_t elapsed){
      // These inputs would ordinarily switch profile/start motion or AP counting.
      if(elapsed%100==0)lever((elapsed/100)%2?MIRROR_SWITCH_DRIVER_AUTO:MIRROR_SWITCH_PASSENGER);
    });
    CHECK(autoServices>=4000/CONTROL_TASK_PERIOD_MS-1 && autoFrames==6);
    CHECK(!g_controlState.timerRunning);
    CHECK(FakeNvs::writes.empty() && FakeNvs::data==stored);
    for(const auto &memory:g_profileMemories)CHECK(!memory.normalValid && !memory.reverseValid);
    CHECK(!driverApStarted);
    // Exercise the actual TX task, including accumulated/skipped notifications.
    autoTuneTxSink()=observePair;
    for(bool firstLeft:{false,true}) {
      pairCommands.clear();pairTimes.clear();notificationIndex=0;
      notifications={1,2,3,1,4,1,2,3,1,1,5};
      mirrorAutoTuneDrivePair(MirrorMoveCommand::LeftMirrorDown,MirrorMoveCommand::RightMirrorDown,5,5,firstLeft);
      const auto oldState=g_controlState;
      transmitMirrorSlot(oldState,!firstLeft);CHECK(pairCommands.empty());
      try{mirrorTxTask(nullptr);}catch(const EndRun &){}
      CHECK(pairCommands.size()==10 && g_controlState.leftFramesRemaining==0 && g_controlState.rightFramesRemaining==0);
      for(unsigned i=0;i<10;++i){
        const bool left=firstLeft^(i%2!=0);
        CHECK(pairCommands[i]==(left?MirrorMoveCommand::LeftMirrorDown:MirrorMoveCommand::RightMirrorDown));
        if(i)CHECK(pairTimes[i]-pairTimes[i-1]>=mirrorTuning().slotMs*1000LL);
      }
      mirrorAutoTuneStop();
      pairCommands.clear();pairTimes.clear();notificationIndex=0;notifications={2,1,3,2,1,1,4};
      mirrorAutoTuneDrivePair(MirrorMoveCommand::LeftMirrorUp,MirrorMoveCommand::RightMirrorUp,3,4,false);
      transmitMirrorSlot(oldState,firstLeft);CHECK(pairCommands.empty()); // Prior generation is rejected.
      try{mirrorTxTask(nullptr);}catch(const EndRun &){}
      CHECK(pairCommands.size()==7);
      for(unsigned i=0;i<7;++i)CHECK(pairCommands[i]==(i%2?MirrorMoveCommand::LeftMirrorUp:MirrorMoveCommand::RightMirrorUp));
      mirrorAutoTuneStop();
    }
    std::cout<<"PASS real control: five left + one right frame, exclusive loop, no profile/learning writes\n";
    std::cout<<"PASS production TX task: paired 5+5, both starting sides, skipped slots, remaining budgets, stale generations\n";
  } catch(const std::exception &e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
