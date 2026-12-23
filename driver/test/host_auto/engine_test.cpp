// Paired calibration engine with independent mirror physics and radio clocks.
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <cmath>
#include "../../src/storage/mirror_tuning.cpp"
int64_t autoClockUs=1000000;
bool autoBusOk=true;
static float chipTemp=25;
inline float temperatureRead(){return chipTemp;}
#include "../../src/calibration/auto_tune.cpp"
static uint8_t remaining[2]{};
static MirrorMoveCommand driving[2]{};
static bool active=false,nextLeft=true;
static unsigned sends=0,attempts=0,activeRequests=0;
static int64_t nextSlotUs=0,txPendingUntilUs=0;
struct Sent {unsigned segment,side;int64_t at;MirrorMoveCommand command;};
static std::vector<Sent> sent;
static bool deferred=false;
static Sent deferredEvent{};
bool mirrorSensorsSetMode(MirrorSensorMode m){active=m==MirrorSensorMode::Active;if(active)++activeRequests;return true;}
bool mirrorAutoTuneTxPending(){return autoClockUs<txPendingUntilUs;}
void mirrorAutoTuneStop(){remaining[0]=remaining[1]=0;}
void mirrorAutoTuneDrive(MirrorMoveCommand,uint8_t){throw std::runtime_error("single-mirror API used");}
void mirrorAutoTuneDrivePair(MirrorMoveCommand l,MirrorMoveCommand r,uint8_t nl,uint8_t nr,bool firstLeft){
  if(nl>5 || nr>5)throw std::runtime_error("budget");
  driving[0]=l;driving[1]=r;remaining[0]=nl;remaining[1]=nr;nextLeft=firstLeft;
  nextSlotUs=autoClockUs+mirrorTuning().slotMs*1000;
}
#define CHECK(x)do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
int main(int argc,char **argv){try{
  using namespace auto_tune;
  CHECK(argc==2);std::string name=argv[1];CHECK(mirrorTuningBegin());
  if(name=="success140" || name=="success500") {
    auto t=mirrorTuning();t.slotMs=name=="success500"?500:140;CHECK(mirrorTuningSave(t) && mirrorTuningBegin());
  }
  if(name=="inactive"){
    CHECK(autoTuneBootBegin(true) && !autoTuneControlService() && !autoTuneSampleSink() && !autoTuneTxSink());
    CHECK(FakeNvs::writes.empty() && !buffer);std::cout<<"PASS engine inactive\n";return 0;
  }
  const auto old=mirrorTuning();
  FakeNvs::data["mirrorPos"]["keep"]={1,2,3};const auto positions=FakeNvs::data["mirrorPos"];
  CHECK(setArmed(true) && autoTuneBootBegin(true) && autoTuneControlService());
  if(name=="storage_failure")FakeNvs::failKey="mirrorTune:values";
  CanRxSnapshot can{};can.gearValid=can.mirrorValid=can.mirrorSwitchValid=true;
  can.gearState=GEAR_STATE_PARK;can.mirrorSwitchState=can.mirrorState=MIRROR_SWITCH_DRIVER_AUTO;
  MirrorSensorSnapshot s{};
  s.leftHorizontalValid=s.leftVerticalValid=s.rightHorizontalValid=s.rightVerticalValid=true;
  int value[4]={1500,1500,1500,1500},motion[4]{},sign[4]{},lastDirection[4]{};
  bool reboot=false,radioRetried=false,lateFault=false;
  unsigned terminalWrites=0;
  int64_t radioBlockedUntil=0;
  struct Delayed {uint16_t h,v;int64_t at;};std::vector<Delayed> delayed;size_t delivered=0;
  FakeNvs::beforeWrite=[&]{CHECK(!capturing.load() && !remaining[0] && !remaining[1] && !mirrorAutoTuneTxPending());
    if(name=="terminal_retry" && phase==Phase::Finishing)FakeNvs::failKey=(++terminalWrites==1)?"mirrorAuto:state":"";
    if(name=="slow_storage")autoClockUs+=350000;};
  try{for(unsigned tick=0;tick<20000;++tick){
    autoClockUs+=20000;can.gearLastMs=autoClockUs/1000;
    if(deferred && !mirrorAutoTuneTxPending()) {
      deferred=false;++sends;sent.push_back(deferredEvent);
      autoTuneTxSink()(deferredEvent.command,ESP_OK,autoClockUs);
    }
    can.gearValid=!(name=="gear_missing" && tick>2) && !(name=="gear_late" && tick<25);
    if(name=="gear_gap" && tick>2)can.gearLastMs=1000;
    ++can.mirrorRxCount;
    if(sends>=3){
      if(name=="park_cancel")can.gearState=GEAR_STATE_DRIVE;
      if(name=="user_cancel")can.mirrorSwitchState=MIRROR_SWITCH_PASSENGER;
      if(name=="bus_failure")autoBusOk=false;
      if(name=="fast_bus_recovery")++can.recovery.epoch;
      if(name=="hot")chipTemp=95;
      if(name=="radio_retry" && !radioRetried){radioRetried=true;radioBlockedUntil=autoClockUs+20000;}
    }
    if((name=="late_failure" || name=="terminal_retry") && trial==4 && sends>=43)can.mirrorSwitchState=MIRROR_SWITCH_PASSENGER;
    if(name=="pending_cancel" && attempts==3)can.mirrorSwitchState=MIRROR_SWITCH_PASSENGER;
    // Failure at a new boundary must not copy the previous segment's TX times.
    if(name=="boundary_failure" && trial==1 && phase==Phase::Saving && !lateFault){FakeNvs::failKey="mirrorAuto:state";lateFault=true;}
    if(remaining[nextLeft?0:1] && autoClockUs>=nextSlotUs && !mirrorAutoTuneTxPending()){
      const unsigned side=nextLeft?0:1;const auto command=driving[side];--remaining[side];++attempts;
      const int rc=((name=="first_tx_failure" && attempts==1) || (name=="right_tx_failure" && attempts==2) ||
                    (name=="tx_failure" && attempts==6))?-1:0;
      const bool delay=name=="pending_cancel" && attempts==3;
      if(delay){deferred=true;deferredEvent={trial,side,autoClockUs,command};txPendingUntilUs=autoClockUs+80000;}
      else autoTuneTxSink()(command,rc,autoClockUs);
      if(!rc){
        if(!delay){sent.push_back({trial,side,autoClockUs,command});++sends;}
        const bool vertical=trial<6,positive=(trial%2)!=0;const unsigned axis=side*2+vertical;
        sign[axis]=(positive?1:-1)*(side?-1:1);
        motion[axis]=(name=="backlash" && sign[axis]!=lastDirection[axis])?0:12;
        if(name=="asymmetric" && side)motion[axis]=18;
        if(name=="right_no_motion" && side)motion[axis]=0;
        if(name=="no_motion")motion[axis]=0;
        lastDirection[axis]=sign[axis];
      }
      nextLeft=!nextLeft;nextSlotUs+=mirrorTuning().slotMs*1000;
      if(name=="pending_tx")txPendingUntilUs=autoClockUs+60000;
    }
    for(unsigned axis=0;axis<4;++axis)if(motion[axis]){--motion[axis];value[axis]+=sign[axis]*3;}
    int jitter[2]={static_cast<int>(tick%3)-1,static_cast<int>(tick%3)-1};
    if(trial==0){
      if(phase==Phase::Pre && (name=="pre_fail" || (name=="pre_retry" && measurementRetries[0]==0)))jitter[0]*=30;
      for(unsigned side=0;side<2;++side){const auto c=captureSnapshot(side);const auto elapsed=autoClockUs-c.lastTx;
        if(c.sent==5 && elapsed>=900000 &&
           ((name=="post_fail" && side==1) || (name=="post_retry" && side==0 && elapsed<1600000)))jitter[side]*=30;
      }
    }
    s.mode=active?MirrorSensorMode::Active:MirrorSensorMode::Idle;
    s.rightModeCommandAcknowledged=active && autoClockUs>=radioBlockedUntil;s.rightCommandAckPeriodMs=20;
    s.leftHorizontalPositionSensorMv=value[0]+jitter[0];s.leftVerticalPositionSensorMv=value[1]+jitter[0];
    s.rightHorizontalPositionSensorMv=value[2]+jitter[1];s.rightVerticalPositionSensorMv=value[3]+jitter[1];
    if(name=="success" && tick<150){s.leftHorizontalPositionSensorMv=3157;CHECK(!originReady && !sends);}
    if(name=="sensor_invalid")s.leftVerticalPositionSensorMv=0;
    if((name=="range_recovers" || name=="range_no_packet" || name=="range_same_seq") && tick==162)s.rightHorizontalPositionSensorMv=3101;
    const bool blocked=(name=="radio_loss" && sends>=3) ||
      (name=="right_post_radio_loss" && captureSnapshot(0).done) ||
      (name=="range_no_packet" && tick>162) || (name=="range_same_seq" && tick>162 && tick<166) || autoClockUs<radioBlockedUntil;
    if(active){
      s.leftActiveSampleUs=autoClockUs;++s.leftSampleCount;
      autoTuneSampleSink()(true,s.leftHorizontalPositionSensorMv,s.leftVerticalPositionSensorMv,autoClockUs);
      if(name=="delayed_radio"){
        delayed.push_back({s.rightHorizontalPositionSensorMv,s.rightVerticalPositionSensorMv,autoClockUs});
        while(delivered<delayed.size() && autoClockUs-delayed[delivered].at>=160000){
          const auto &d=delayed[delivered++];s.rightHorizontalPositionSensorMv=d.h;s.rightVerticalPositionSensorMv=d.v;
          s.rightActiveSampleUs=d.at;++s.rightSequence;autoTuneSampleSink()(false,d.h,d.v,d.at);
        }
      }else if(!blocked){s.rightActiveSampleUs=autoClockUs;++s.rightSequence;
        autoTuneSampleSink()(false,s.rightHorizontalPositionSensorMv,s.rightVerticalPositionSensorMv,autoClockUs);}
    }
    if(name=="sample_retry" && phase==Phase::Pre && captureSnapshot(1).used && !radioRetried){
      radioRetried=true;autoTuneSampleSink()(false,s.rightHorizontalPositionSensorMv,s.rightVerticalPositionSensorMv,s.rightActiveSampleUs);
    }
    if(name=="sync_sample" && tick<30){s.rightActiveSampleUs=0;s.rightHorizontalPositionSensorMv=0;CHECK(!originReady);}
    s.leftLastMs=s.leftActiveSampleUs/1000;s.rightLastMs=s.rightActiveSampleUs/1000;
    autoTuneControlService()(can,s,autoClockUs);
    if(name=="boundary_failure" && lateFault && phase==Phase::Finishing)FakeNvs::failKey.clear();
  }}catch(const std::runtime_error &e){if(std::string(e.what())!="restart")throw;reboot=true;}
  CHECK(reboot && !remaining[0] && !remaining[1]);
  StoredState state{};CHECK(readState(state) && !state.armed && state.format==ResultFormat::Alternating);
  CHECK(FakeNvs::data["mirrorPos"]==positions);
  MirrorTuning stored{};uint32_t generation=0;CHECK(mirrorTuningReadStoredWithGeneration(stored,generation));
  const bool success=name=="success" || name=="success140" || name=="success500" || name=="asymmetric" ||
    name=="slow_storage" || name=="pending_tx" || name=="gear_late" || name=="gear_gap" || name=="gear_missing" ||
    name=="delayed_radio" || name=="range_recovers" || name=="range_same_seq" || name=="sync_sample" ||
    name=="pre_retry" || name=="post_retry" || name=="radio_retry" || name=="sample_retry" || name=="backlash";
  if(success){
    if(state.status!=Status::Success)std::cerr<<"status="<<int(state.status)<<" error="<<int(state.error)<<" segment="<<state.trialNumber<<" side="<<state.failedMirror<<"\n";
    CHECK(state.status==Status::Success && state.completedTrials==24 && state.completedSegments==12);
    CHECK(sends==120 && attempts==120 && generation==1 && sent.size()==120);
    double sum=0;uint64_t settling=0;double lead[2][2][2]{};
    for(unsigned segment=0;segment<12;++segment)for(unsigned slot=0;slot<10;++slot){
      const auto &event=sent[segment*10+slot];const unsigned side=(((segment/2)%2)?1:0)^(slot%2);
      CHECK(event.segment==segment && event.side==side);
      CHECK(mirrorCommandIncreasesVoltage(event.command)==((segment%2)==0?side==1:side==0));
      CHECK(state.timing[segment*2+side].txUs[slot/2]==event.at);
    }
    for(unsigned i=0;i<24;++i){const auto &r=state.continuousTrials[i];const auto &t=state.timing[i];
      CHECK(r.available && r.error==Error::None && r.txCount==5 && t.firstSampleUs>0 && t.lastSampleUs>t.txUs[4]);
      sum+=t.travelMv;settling+=t.settleUs;
      const unsigned segment=i/2,side=i%2,axis=segment<6?1:0;
      const bool inc=(segment%2)?side==0:side==1;
      lead[side][axis][inc?0:1]+=t.leadMv;
    }
    CHECK(stored.initialSkipMv==static_cast<uint32_t>(lround(sum*3/200)) && stored.noCorrectionMv==static_cast<uint32_t>(lround(sum/240)));
    CHECK(stored.twoFrameMv==static_cast<uint32_t>(lround(sum/80)) && stored.learningStepMv==static_cast<uint32_t>(lround(sum/480)));
    CHECK(stored.overshootMv==stored.noCorrectionMv && stored.undershootMv==stored.noCorrectionMv);
    CHECK(stored.initialSettleMs==(settling+12000)/24000+20);
    for(unsigned side=0;side<2;++side)for(unsigned axis=0;axis<2;++axis){
      CHECK(stored.leadStop[side][axis].increasingMv==lround(lead[side][axis][0]/3));
      CHECK(stored.leadStop[side][axis].decreasingMv==lround(lead[side][axis][1]/3));
    }
    CHECK(stored.slotMs==old.slotMs && stored.learningStreak==old.learningStreak && stored.correctionSettleMs==old.correctionSettleMs);
    if(name=="post_retry" || name=="asymmetric")CHECK(stored.initialSettleMs<state.maxSettleMs+20);
    if(name=="pre_retry" || name=="post_retry")CHECK(state.continuousTrials[0].retryCount>0);
    if(name=="radio_retry" || name=="sample_retry")CHECK(activeRequests==2);
    CHECK(mirrorTuningBegin() && memcmp(&mirrorTuning(),&stored,sizeof(stored))==0);
  }else{
    CHECK(state.status!=Status::Success && generation==0 && memcmp(&stored,&old,sizeof(stored))==0);
    if(name=="post_fail" || name=="right_no_motion" || name=="right_post_radio_loss"){
      CHECK(sends==10 && state.completedTrials==1 && state.failedMirror==2);
      CHECK(state.continuousTrials[0].error==Error::None && state.continuousTrials[0].txCount==5);
      CHECK(state.continuousTrials[1].error!=Error::None);
    }
    if(name=="pre_fail")CHECK(!sends && state.continuousTrials[0].retryCount==2 && state.error==Error::Noise);
    if(name=="first_tx_failure" || name=="right_tx_failure"){
      StartFailure f{};CHECK(readStartFailure(f) && f.requestedFrames==10 && f.confirmedFrames==sends);
      CHECK(state.failedMirror==(name=="first_tx_failure"?1U:2U) && state.error==Error::Can);
    }
    if(name=="fast_bus_recovery")CHECK(state.error==Error::Can);
    if(name=="terminal_retry")CHECK(terminalWrites==2 && state.error==Error::User && state.completedTrials==8);
    if(name=="late_failure")CHECK(state.completedSegments==4 && state.completedTrials==8 && state.trialNumber==5);
    if(name=="boundary_failure"){
      CHECK(state.completedTrials==2 && state.trialNumber==2);
      CHECK(state.continuousTrials[2].txCount==0 && state.timing[2].txUs[0]==0);
    }
  }
  if(name=="range_no_packet")CHECK(state.failedMirror==2 && state.error==Error::Communication);
  if(name=="range_recovers"){
    StartFailure f{};CHECK(readStartFailure(f) && f.recheckAxis==3 && f.firstOutMv==3101 && f.confirmedFrames==10);
  }
  if(name=="radio_loss")CHECK(activeRequests==4 && state.error==Error::Communication && state.failedMirror==2);
  if(name=="right_post_radio_loss")CHECK(activeRequests==4 && state.error==Error::Communication &&
      state.timing[0].radioRetries==0 && state.timing[1].radioRetries==3);
  if(name=="pending_cancel"){
    CHECK(sends==3 && state.error==Error::User && !deferred);
    CHECK(state.continuousTrials[0].txCount==2 && state.continuousTrials[1].txCount==1);
    CHECK(state.timing[0].txUs[1]>deferredEvent.at);
  }
  if(name=="sensor_invalid")CHECK(!sends && state.failedMirror==1 && state.error==Error::Bounds);
  CHECK(!buffer && !capturing.load() && !autoTunePassengerTrialActive());
  std::cout<<"PASS paired engine "<<name<<" sends="<<sends<<" completed="<<state.completedTrials<<" error="<<int(state.error)<<" settle="<<stored.initialSettleMs<<"\n";
}catch(const std::exception &e){std::cerr<<"FAIL "<<e.what()<<" sends="<<sends<<" trial="<<int(auto_tune::trial)<<"\n";return 1;}}
