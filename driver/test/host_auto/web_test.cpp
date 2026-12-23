#include <iostream>
#include <stdexcept>
#include "fixture.h"
#include "../../src/control/lead_stop_learning.cpp"
#include "../../src/web/ap_web.cpp"
#define CHECK(x)do{if(!(x))throw std::runtime_error(#x);}while(0)
int main(){
  WebServer events;
  mirrorWebSendFaultLog(events);
  CHECK(events.status==200 && events.body.find("기록된 제어 오류가 없습니다")!=std::string::npos);
  fault_log::History legacy{};legacy.version=1;legacy.count=1;legacy.entries[0].uptimeMs=777;
  const auto *raw=reinterpret_cast<const uint8_t*>(&legacy);
  FakeNvs::data["mirrorEvents"]["history"]={raw,raw+128};
  fault_log::History upgraded{};CHECK(fault_log::load(upgraded) && upgraded.entries[0].uptimeMs==777);
  for(unsigned n=1;n<=12;++n)
    CHECK(fault_log::append({n,fault_log::Reason::CorrectionTx,GEAR_STATE_DRIVE,1,2,3,0,{2,0x13}},-1));
  fault_log::History history{};
  CHECK(fault_log::load(history) && history.count==10);
  for(unsigned i=0;i<10;++i)CHECK(history.entries[i].uptimeMs==12-i);
  FakeNvs::failKey="mirrorEvents:history";
  CHECK(!fault_log::append({13,fault_log::Reason::GearTimeout,0,0,0,0,0,{}}));
  FakeNvs::failKey.clear();
  mirrorWebSendFaultLog(events);
  CHECK(events.status==200 && events.body.find("추가보정 CAN 송신 실패")!=std::string::npos);
  CHECK(events.body.find("12ms · 기어 D · P2")<events.body.find("11ms · 기어 D · P2"));
  CHECK(fault_log::load(history) && history.count==10 && history.entries[0].uptimeMs==12);
  CHECK(events.body.find("보조석 명령 0x13 · CAN 반환 코드 -1")!=std::string::npos);
  const auto tuningHtml=mirrorTuningWebForm();
  const char *labels[]={"오른쪽으로 이동","왼쪽으로 이동","위쪽으로 이동","아래쪽으로 이동",
                        "왼쪽으로 이동","오른쪽으로 이동","아래쪽으로 이동","위쪽으로 이동"};
  for(unsigned i=0;i<8;++i){
    const std::string prefix="for='lead"+std::to_string(i)+"'><span>"+labels[i]+"</span>";
    CHECK(tuningHtml.find(prefix)!=std::string::npos);
  }
  WebServer server;
  CHECK(autoTuneWebForm(false).find("/auto-tune")!=std::string::npos);
  server.fields["enabled"]="1";autoTuneWebSave(server);CHECK(server.status==303);
  auto_tune::StoredState s{};CHECK(auto_tune::readState(s) && s.armed);
  CHECK(autoTuneWebForm(true).find(" checked")!=std::string::npos);
  server.fields["enabled"]="bogus";autoTuneWebSave(server);CHECK(server.status==400);
  CHECK(auto_tune::readState(s) && s.armed);
  server.fields.clear();autoTuneWebSave(server);CHECK(server.status==303);
  CHECK(auto_tune::readState(s) && !s.armed);
  FakeNvs::failKey="mirrorAuto:state";server.fields["enabled"]="1";
  autoTuneWebSave(server);CHECK(server.status==500);
  CHECK(auto_tune::readState(s) && !s.armed);
  FakeNvs::failKey.clear();

  s.format=auto_tune::ResultFormat::Sequential;
  s.status=auto_tune::Status::Failed;
  s.error=auto_tune::Error::Communication;
  s.trialNumber=16;
  CHECK(auto_tune::writeState(s));
  const auto failedTrial=autoTuneWebForm(false);
  CHECK(failedTrial.find("보조석 수평 우향 · 2번째 · 연속 구동")!=std::string::npos);
  CHECK(failedTrial.find("새 센서값을 확인하지 못했습니다")!=std::string::npos);
  s.continuousTrials[0].available=1;s.continuousTrials[0].leadMv=17;
  s.continuousTrials[15].available=1;
  s.continuousTrials[15].error=auto_tune::Error::Communication;
  CHECK(auto_tune::writeState(s));
  const auto failedDetails=autoTuneWebForm(false,true);
  CHECK(failedDetails.find("미리 멈춤 17mV")!=std::string::npos);
  CHECK(failedDetails.find("16 보조석 수평 우향</td><td>실패 · ")!=std::string::npos);
  CHECK(failedDetails.find("미리 멈춤 0mV")==std::string::npos);
  s.trialNumber=17;s.pulsePhase=2;s.error=auto_tune::Error::NoMotion;
  auto &comparison=s.pulseTrials[0];
  comparison.preparation.available=comparison.measurement.available=1;
  comparison.preparation.preMv=comparison.preparation.finalMv=1500;
  comparison.preparation.noiseMv=4;
  comparison.preparation.error=auto_tune::Error::NoMotion;
  comparison.measurement.preMv=1500;comparison.measurement.finalMv=1470;
  comparison.measurement.travelMv=30;comparison.measurement.noiseMv=4;
  auto &diagnostic=comparison.measurement;
  diagnostic.diagnosticsValid=1;diagnostic.travelMilliMv=30000;
  diagnostic.preMeanMilliMv=1500000;diagnostic.finalMeanMilliMv=1470000;
  diagnostic.confidenceMilliMv=500;diagnostic.preSamples=diagnostic.finalSamples=31;
  diagnostic.preNoiseMv=diagnostic.finalNoiseMv=4;
  diagnostic.txCount=1;diagnostic.txAtUs=5000000;diagnostic.preEndUs=4900000;
  s.continuousTrials[0]={12,4,240,1};
  CHECK(auto_tune::writeState(s));
  auto_tune::StoredState reloaded{};
  CHECK(auto_tune::readState(reloaded));
  CHECK(reloaded.pulseTrials[0].measurement.travelMv==30);
  const auto summaryHtml=autoTuneWebForm(false);
  CHECK(summaryHtml.find("/auto-tune/details")!=std::string::npos);
  CHECK(summaryHtml.find("30.000mV")==std::string::npos);
  const auto comparisonHtml=autoTuneWebForm(false,true);
  CHECK(comparisonHtml.find("17~20번째 준비·본측정 비교")!=std::string::npos);
  CHECK(comparisonHtml.find("30.000mV")!=std::string::npos);
  CHECK(comparisonHtml.find("불확실성 경계 0.500mV")!=std::string::npos);
  CHECK(comparisonHtml.find("표본 31 / 31")!=std::string::npos);
  CHECK(comparisonHtml.find("1~16번째 측정 자료 · 진단용")!=std::string::npos);
  CHECK(comparisonHtml.find("12mV")!=std::string::npos);
  CHECK(comparisonHtml.find("이번 측정의 조정값 미적용")!=std::string::npos);
  CHECK(comparisonHtml.find("단일 프레임 · 본측정")!=std::string::npos);
  CHECK(comparisonHtml.find("미측정")!=std::string::npos);
  s.invalidTuningField=1;s.error=auto_tune::Error::InvalidTuning;
  CHECK(auto_tune::writeState(s));
  CHECK(autoTuneWebForm(false).find("학습 변경량이 0mV")!=std::string::npos);
  auto_tune::StartFailure startFailure{};
  startFailure.stage=auto_tune::StartStage::Baseline;
  startFailure.error=auto_tune::Error::Bounds;
  startFailure.validAxes=15;startFailure.rejectedAxis=3;startFailure.mv[2]=82;
  auto_tune::writeStartFailure(startFailure);
  CHECK(autoTuneWebForm(false).find("보조석 수평 82mV (범위 탈락)")!=std::string::npos);
  startFailure.recheckAxis=3;startFailure.firstOutMv=81;startFailure.recheckMv=82;startFailure.recheckSamples=2;
  auto_tune::writeStartFailure(startFailure);
  CHECK(autoTuneWebForm(false).find("최초 81mV → 재확인 82mV")!=std::string::npos);
  startFailure.stage=auto_tune::StartStage::Sending;startFailure.requestedFrames=5;
  auto_tune::writeStartFailure(startFailure);
  CHECK(autoTuneWebForm(false).find("첫 구간 요청 5회 · TWAI 확인 0회")!=std::string::npos);
  CHECK(auto_tune::setArmed(true));
  CHECK(autoTuneWebForm(false).find("첫 구동 요청 후 중단")==std::string::npos);

  // New paired records stay compact on the root page; detailed rows are streamed.
  s=auto_tune::StoredState{};s.status=auto_tune::Status::Success;
  s.completedTrials=24;s.completedSegments=12;s.candidate.initialSettleMs=321;
  for(unsigned i=0;i<24;++i){
    s.continuousTrials[i].available=1;s.continuousTrials[i].txCount=5;
    s.timing[i].travelMv=152.55;s.timing[i].leadMv=10.49;s.timing[i].settleUs=301000;
    s.timing[i].firstSampleUs=1000000;s.timing[i].lastSampleUs=8000000;
    for(unsigned j=0;j<5;++j)s.timing[i].txUs[j]=1234567890123LL+i*10000000+j*150000;
  }
  CHECK(auto_tune::writeState(s));
  const auto pairedSummary=autoTuneWebForm(false);
  CHECK(pairedSummary.find("12 / 12구간")!=std::string::npos && pairedSummary.find("24 / 24개")!=std::string::npos);
  CHECK(pairedSummary.find("321ms (24개 산술평균 + 20ms)")!=std::string::npos);
  CHECK(pairedSummary.find("30.510mV")!=std::string::npos && pairedSummary.find("1234567890123")==std::string::npos);
  WebServer details;autoTuneWebSendDetails(details);
  CHECK(details.status==200 && details.contentLength==CONTENT_LENGTH_UNKNOWN && details.chunks>=28);
  CHECK(details.body.find("12구간 · 수평 우향 · 3회차 · 보조석")!=std::string::npos);
  CHECK(details.body.find("1234567890123")!=std::string::npos);
  CHECK(details.body.find("분석 센서 자료 시작/끝")!=std::string::npos);
  CHECK(details.body.length()>25000 && details.maxChunk<10000);
  s.status=auto_tune::Status::Failed;s.error=auto_tune::Error::Communication;
  s.trialNumber=12;s.failedMirror=2;s.completedSegments=11;s.completedTrials=23;
  s.continuousTrials[23].error=auto_tune::Error::Communication;s.continuousTrials[23].txCount=3;
  CHECK(auto_tune::writeState(s));
  CHECK(autoTuneWebForm(false).find("12구간 · 수평 우향 · 3회차 · 보조석")!=std::string::npos);
  WebServer partial;autoTuneWebSendDetails(partial);
  CHECK(partial.body.find("확인 송신 3 / 5회")!=std::string::npos && partial.body.find("성공 · 확인 송신 5 / 5회")!=std::string::npos);
  CHECK(autoTuneWebForm(false).find("이번 측정의 새 설정 미적용")!=std::string::npos);
  std::cout<<"PASS AP paired summary, 24 streamed rows, raw values/times, partial failure; max chunk="<<details.maxChunk<<" bytes\n";

  const auto seedPositions=[]() {
    const MirrorPositionSet normal{1100,1200,1300,1400};
    const MirrorPositionSet reverse{2100,2200,2300,2400};
    for(uint8_t i=0;i<MIRROR_PROFILE_COUNT;++i) {
      const auto profile=static_cast<MirrorProfileId>(i);
      CHECK(mirrorPositionStorageSaveNormal(profile,normal));
      CHECK(mirrorPositionStorageSaveReverse(profile,reverse));
    }
  };
  const auto checkResetPositions=[]() {
    for(uint8_t i=0;i<MIRROR_PROFILE_COUNT;++i) {
      MirrorPositionMemory memory{};
      CHECK(mirrorPositionStorageLoad(static_cast<MirrorProfileId>(i),memory));
      CHECK(memory.normalValid && memory.reverseValid);
      for(const auto *position:{&memory.normal,&memory.reverse}) {
        CHECK(position->leftHorizontalMv==1200 && position->leftVerticalMv==1200 &&
              position->rightHorizontalMv==1200 && position->rightVerticalMv==1200);
      }
    }
  };
  seedPositions();
  FakeNvs::data["mirrorPos"]["sentinel"]={9};
  FakeNvs::data["mirrorPos2"]["sentinel"]={8};
  CHECK(mirrorTuningSave(mirrorTuningDefaults()));
  CHECK(leadStopLearningSaveEnabledSetting(true));
  CHECK(leadStopLearningBegin());
  g_records[0].adjustmentMv=37;
  CHECK(saveRecord(0,g_records[0]));
  const auto beforeReset=FakeNvs::data;
  const auto writesBeforeView=FakeNvs::writes.size();
  WebServer root;
  mirrorWebSendRoot(root,300);
  CHECK(root.status==200 && root.body.find("action='/positions/reset'")!=std::string::npos);
  CHECK(root.body.find("모든 위치값 1.2V로 초기화")!=std::string::npos);
  CHECK(FakeNvs::writes.size()==writesBeforeView); // Viewing never resets targets.
  WebServer reset;
  mirrorWebResetPositions(reset);
  CHECK(reset.status==303 && reset.headers["Location"]=="/?positions_reset=1#positions");
  checkResetPositions(); // Read through the same loader used on the next boot.
  CHECK(FakeNvs::data["mirrorPos"]["sentinel"]==beforeReset.at("mirrorPos").at("sentinel"));
  CHECK(FakeNvs::data["mirrorPos2"]["sentinel"]==beforeReset.at("mirrorPos2").at("sentinel"));
  for(const auto &ns:beforeReset) {
    if(ns.first!="mirrorPos" && ns.first!="mirrorPos2")CHECK(FakeNvs::data[ns.first]==ns.second);
  }
  root.fields["positions_reset"]="1";
  mirrorWebSendRoot(root,300);
  CHECK(root.body.find("복귀·후진 위치를 모두 1.2V로 초기화했습니다.")!=std::string::npos);

  // Every one of the four flash writes can fail; never report complete success.
  for(const char *failed:{"mirrorPos:normal","mirrorPos:reverse","mirrorPos2:normal","mirrorPos2:reverse"}) {
    seedPositions();
    const auto previous=FakeNvs::data;
    FakeNvs::failKey=failed;
    WebServer failure;
    mirrorWebResetPositions(failure);
    CHECK(failure.status==500 && !failure.headers.count("Location"));
    CHECK(failure.body.find("일부 위치값이 변경됐을 수 있습니다.")!=std::string::npos);
    const std::string key=failed;
    const auto split=key.find(':');
    CHECK(FakeNvs::data[key.substr(0,split)][key.substr(split+1)]==
          previous.at(key.substr(0,split)).at(key.substr(split+1)));
    FakeNvs::failKey.clear();
    WebServer retry;
    mirrorWebResetPositions(retry);
    CHECK(retry.status==303);
    checkResetPositions();
  }
  FakeNvs::data.clear();
  CHECK(mirrorPositionStorageResetAll()); // First-time/empty profiles also get all targets.
  checkResetPositions();
  std::cout<<"PASS AP position reset: all 16 target values, persistence, unrelated settings, four write failures and retry\n";
  std::cout<<"PASS web reservation form, enable/cancel POST, malformed input and storage failure\n";
}
