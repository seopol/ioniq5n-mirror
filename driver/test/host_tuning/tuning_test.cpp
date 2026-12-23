#include <iostream>
#include <fstream>
#include <regex>
#include <stdexcept>
#include "../host_auto/fixture.h"
#include "../../src/control/lead_stop_learning.cpp"
#include "../../src/web/ap_web.cpp"
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(0)

int main(int argc, char **argv) {
  CHECK(mirrorTuningBegin());
  const auto defaults=mirrorTuningDefaults();
  CHECK(mirrorTuning().slotMs==65 && mirrorTuning().initialSettleMs==195 && mirrorTuning().correctionSettleMs==20);
  const auto &active = mirrorTuning();
  CHECK(active.initialSkipMv == 32 && active.noCorrectionMv == 9 && active.twoFrameMv == 27);
  CHECK(active.overshootMv == 9 && active.undershootMv == 9);
  CHECK(active.learningStreak == 3 && active.learningStepMv == 4);
  for (const auto &side : active.leadStop)
    for (const auto &axis : side)
      CHECK(axis.increasingMv == 32 && axis.decreasingMv == 32);
  CHECK(FakeNvs::writes.empty());
  uint32_t n=9;
  for (const char *s : {"", "-1", "+1", "1.2", " 1", "1x", "4294967296"}) CHECK(!mirrorTuningParseUnsigned(s,n));
  CHECK(mirrorTuningParseUnsigned("4294967295",n) && n==UINT32_MAX);
  auto v=defaults;
  v.initialSkipMv=45; v.slotMs=180; v.initialSettleMs=350; v.correctionSettleMs=75;
  v.leadStop[1][1].decreasingMv=123;
  CHECK(mirrorTuningSave(v));
  CHECK(mirrorTuning().slotMs==65); // Save never changes active control settings.
  MirrorTuning loaded{}; CHECK(mirrorTuningReadStored(loaded));
  CHECK(loaded.initialSkipMv==45 && loaded.slotMs==180 && loaded.leadStop[1][1].decreasingMv==123);
  CHECK(mirrorTuningBegin() && mirrorTuning().slotMs==180);
  const auto good=FakeNvs::data["mirrorTune"]["values"];
  for (int i=0;i<8;++i) {
    auto invalid=v;
    if (i==0) invalid.slotMs=CONTROL_TASK_PERIOD_MS;
    if (i==1) invalid.noCorrectionMv=invalid.twoFrameMv;
    if (i==2) invalid.learningStreak=256;
    if (i==3) invalid.learningStepMv=0;
    if (i==4) invalid.correctionSettleMs=0;
    if (i==5) invalid.leadStop[0][1].increasingMv=1501;
    if (i==6) invalid.overshootMv=3101;
    if (i==7) invalid.initialSkipMv=3101;
    CHECK(!mirrorTuningSave(invalid)); CHECK(FakeNvs::data["mirrorTune"]["values"]==good);
  }
  FakeNvs::failKey="mirrorTune:values"; v.slotMs=200;
  CHECK(!mirrorTuningSave(v) && FakeNvs::data["mirrorTune"]["values"]==good);
  FakeNvs::failKey.clear();
  FakeNvs::data["mirrorTune"]["values"][10]^=1;
  CHECK(!mirrorTuningBegin() && mirrorTuning().slotMs==65);
  CHECK(!leadStopLearningBegin()); // Unknown tuning generation must disable old learning.
  FakeNvs::data["mirrorTune"]["values"]=good;
  CHECK(mirrorTuningBegin()); // Simulate a normal boot after storage repair.
  CHECK(leadStopLearningSaveEnabledSetting(true)); CHECK(leadStopLearningBegin());
  g_records[0].adjustmentMv=37; g_records[0].streak=2;
  CHECK(saveRecord(0,g_records[0]));
  FakeNvs::data["mirrorPos"]["sentinel"]={1,2,3};
  const auto positions=FakeNvs::data["mirrorPos"];
  const auto learned=FakeNvs::data["mirrorLead"];
  CHECK(mirrorTuningRestoreDefaults()); CHECK(FakeNvs::data["mirrorLead"]==learned);
  CHECK(leadStopLearningIsEnabled() && g_records[0].adjustmentMv==37);
  FakeNvs::failKey="mirrorLead:clear"; CHECK(!leadStopLearningResetStored());
  CHECK(FakeNvs::data["mirrorLead"]==learned); FakeNvs::failKey.clear();
  CHECK(leadStopLearningResetStored());
  CHECK(g_records[0].adjustmentMv==37); // AP only affects next boot.
  CHECK(FakeNvs::data["mirrorPos"]==positions);
  bool enabled=false; CHECK(leadStopLearningReadEnabledSetting(enabled) && enabled);
  CHECK(leadStopLearningBegin() && leadStopLearningAdjustment(true,false,true)==0);
  CHECK(mirrorTuningBegin());
  auto custom=defaults; custom.learningStreak=1; custom.learningStepMv=17;
  custom.overshootMv=50; custom.undershootMv=50;
  CHECK(mirrorTuningSave(custom) && mirrorTuningBegin());
  LeadStopLearningBatch batch{};
  leadStopLearningObserve(batch,true,false,true,1400,1500);
  CHECK(leadStopLearningCommit(batch)); CHECK(leadStopLearningAdjustment(true,false,true)==-17);
  batch=LeadStopLearningBatch{};
  leadStopLearningObserve(batch,true,false,true,1600,1500);
  CHECK(leadStopLearningCommit(batch)); CHECK(leadStopLearningAdjustment(true,false,true)==0);

  CHECK(mirrorTuningRestoreDefaults());
  WebServer server;
  const std::string html=mirrorTuningWebForm();
  const std::regex input("name='([^']+)' min='[^']+' max='[^']+' value='([^']+)'");
  for (auto it=std::sregex_iterator(html.begin(),html.end(),input);it!=std::sregex_iterator();++it)
    server.fields[(*it)[1].str()]=String((*it)[2].str());
  CHECK(server.fields.size()==14);
  CHECK(html.find("name='overshoot'")==std::string::npos);
  CHECK(html.find("MASTER_")==std::string::npos && html.find("MOTOR_")==std::string::npos);
  server.fields["initial_skip"]="60"; server.fields["slot"]="190"; server.fields["lead7"]="222";
  mirrorTuningWebSave(server); CHECK(server.status==303);
  CHECK(mirrorTuningReadStored(loaded) && loaded.initialSkipMv==60 && loaded.slotMs==190 && loaded.leadStop[1][1].decreasingMv==222);
  CHECK(loaded.overshootMv==defaults.overshootMv && loaded.undershootMv==defaults.undershootMv);
  const auto saved=FakeNvs::data["mirrorTune"]["values"];
  server.fields["initial_skip"]="3101"; mirrorTuningWebSave(server); CHECK(server.status==400);
  CHECK(FakeNvs::data["mirrorTune"]["values"]==saved);
  server.fields["initial_skip"]="60";
  server.fields["lead7"]="65536"; mirrorTuningWebSave(server); CHECK(server.status==400);
  CHECK(FakeNvs::data["mirrorTune"]["values"]==saved);
  server.fields["lead7"]="0"; server.fields["two_frames"]=server.fields["no_correction"];
  mirrorTuningWebSave(server); CHECK(server.status==400);
  server.fields["two_frames"]="27"; server.fields.erase("initial"); mirrorTuningWebSave(server); CHECK(server.status==400);
  // Learning criteria are visible/editable in their own form, preserving all other data.
  CHECK(mirrorTuningReadStored(loaded));
  loaded.overshootMv=24; loaded.undershootMv=24; loaded.learningStepMv=12;
  CHECK(mirrorTuningSaveAuto(loaded)); // Simulate automatic-test output in a new generation.
  WebServer criteria;
  const std::string criteriaHtml=mirrorLearningCriteriaWebForm(false);
  for (auto it=std::sregex_iterator(criteriaHtml.begin(),criteriaHtml.end(),input);it!=std::sregex_iterator();++it)
    criteria.fields[(*it)[1].str()]=String((*it)[2].str());
  CHECK(criteria.fields.size()==4);
  CHECK(criteria.fields["overshoot"]=="24" && criteria.fields["undershoot"]=="24" && criteria.fields["step"]=="12");
  CHECK(criteriaHtml.find("action='/learning/criteria'")!=std::string::npos);
  const auto learningData=FakeNvs::data["mirrorLead"];
  const auto learningFlag=FakeNvs::data["mirrorLearnCfg"];
  uint32_t oldGeneration=0,newGeneration=0;
  CHECK(mirrorTuningReadStoredWithGeneration(loaded,oldGeneration));
  criteria.fields["overshoot"]="31"; criteria.fields["undershoot"]="42";
  criteria.fields["streak"]="4"; criteria.fields["step"]="9";
  criteria.fields["slot"]="999"; // Another form's value cannot change movement tuning.
  mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==303);
  CHECK(criteria.headers["Location"]=="/?criteria_saved=1#learning");
  CHECK(mirrorTuningReadStoredWithGeneration(loaded,newGeneration) && oldGeneration==newGeneration);
  CHECK(loaded.initialSkipMv==60 && loaded.slotMs==190 && loaded.leadStop[1][1].decreasingMv==222);
  CHECK(loaded.overshootMv==31 && loaded.undershootMv==42 && loaded.learningStreak==4 && loaded.learningStepMv==9);
  CHECK(FakeNvs::data["mirrorLead"]==learningData && FakeNvs::data["mirrorLearnCfg"]==learningFlag);
  CHECK(FakeNvs::data["mirrorPos"]==positions);
  CHECK(mirrorTuning().overshootMv==custom.overshootMv); // Next-boot setting only.
  const auto criteriaSaved=FakeNvs::data["mirrorTune"]["values"];
  criteria.fields["overshoot"]="3101"; mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==400);
  criteria.fields["overshoot"]="31"; criteria.fields["undershoot"]="-1";
  mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==400);
  criteria.fields["undershoot"]="42"; criteria.fields.erase("step");
  mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==400);
  CHECK(FakeNvs::data["mirrorTune"]["values"]==criteriaSaved);
  criteria.fields["step"]="9"; FakeNvs::failKey="mirrorTune:values";
  mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==500);
  FakeNvs::failKey.clear(); CHECK(FakeNvs::data["mirrorTune"]["values"]==criteriaSaved);
  // A later movement save preserves the latest criteria, even with stale extra inputs.
  server.fields["initial"]="290"; server.fields["two_frames"]="200";
  server.fields["overshoot"]="999";
  mirrorTuningWebSave(server); CHECK(server.status==303);
  CHECK(mirrorTuningReadStored(loaded) && loaded.overshootMv==31 && loaded.learningStepMv==9);
  const auto repaired=FakeNvs::data["mirrorTune"]["values"];
  FakeNvs::data["mirrorTune"]["values"].back()^=1;
  const auto corrupt=FakeNvs::data["mirrorTune"]["values"];
  mirrorLearningCriteriaWebSave(criteria); CHECK(criteria.status==500);
  mirrorTuningWebSave(server); CHECK(server.status==500);
  CHECK(FakeNvs::data["mirrorTune"]["values"]==corrupt);
  FakeNvs::data["mirrorTune"]["values"]=repaired;
  if (argc>1) std::ofstream(argv[1])<<html;
  std::cout<<"PASS tuning persistence, validation, reset isolation, signed learning, web form and POST\n";
}
