// Actual persistence and learning implementation, with only NVS replaced.
#include <iostream>
#include <stdexcept>
#include "../../src/storage/mirror_tuning.cpp"
#include "../../src/control/lead_stop_learning.cpp"

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)

void resetLearning(bool enabled) {
  FakeNvs::data.clear();
  FakeNvs::writes.clear();
  FakeNvs::accesses.clear();
  FakeNvs::failKey.clear();
  CHECK(leadStopLearningSaveEnabledSetting(enabled));
  CHECK(leadStopLearningBegin());
  FakeNvs::writes.clear();
  FakeNvs::accesses.clear();
}

void observeAndFinish(int error, bool left = true, bool vertical = true,
                      bool increasing = true) {
  LeadStopLearningBatch batch;
  leadStopLearningObserve(batch, left, vertical, increasing,
                          static_cast<uint16_t>(2000 + (increasing ? error : -error)), 2000);
  CHECK(leadStopLearningCommit(batch));
}

int main() {
  try {
    resetLearning(true);
    CHECK(leadStopLearningIsEnabled());
    observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 0);
    CHECK(leadStopLearningBegin());  // ignition off/on between every sample
    observeAndFinish(600);
    CHECK(leadStopLearningBegin());
    observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 10);
    CHECK(leadStopLearningBegin());
    CHECK(leadStopLearningAdjustment(true,true,true) == 10);
    for (int i=0;i<3;++i) observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 20);
    for (int i=0;i<3;++i) observeAndFinish(-600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 10);

    resetLearning(true);
    observeAndFinish(600);
    observeAndFinish(600);
    observeAndFinish(-600); // opposite direction immediately becomes -1
    observeAndFinish(-600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 0);
    observeAndFinish(-600);
    CHECK(leadStopLearningAdjustment(true,true,true) == -10);

    resetLearning(true);
    observeAndFinish(600);
    observeAndFinish(500); // exactly threshold resets streak
    observeAndFinish(600);
    observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true) == 0);
    observeAndFinish(501);
    CHECK(leadStopLearningAdjustment(true,true,true) == 10);
    FakeNvs::writes.clear();
    observeAndFinish(-500);
    CHECK(FakeNvs::writes.empty()); // streak already zero: no redundant write

    resetLearning(true);
    for (bool left : {false,true}) for (bool vertical : {false,true})
      for (bool increasing : {false,true}) {
        for (int i=0;i<3;++i) observeAndFinish(600,left,vertical,increasing);
        CHECK(leadStopLearningAdjustment(left,vertical,increasing)==10);
      }
    CHECK(FakeNvs::data["mirrorLead"].size()==8);
    CHECK(leadStopLearningBegin());
    for (bool left : {false,true}) for (bool vertical : {false,true})
      for (bool increasing : {false,true})
        CHECK(leadStopLearningAdjustment(left,vertical,increasing)==10);

    resetLearning(true);
    LeadStopLearningBatch staged;
    leadStopLearningObserve(staged,true,true,true,2600,2000);
    CHECK(FakeNvs::writes.empty()); // observing never persists
    staged.valid=false; // interrupted move must not count
    CHECK(leadStopLearningCommit(staged));
    CHECK(FakeNvs::writes.empty());
    for(int i=0;i<2;++i) observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true)==0);
    LeadStopLearningBatch once;
    leadStopLearningObserve(once,true,true,true,2600,2000);
    leadStopLearningObserve(once,true,true,true,1400,2000); // one observation per item
    CHECK(leadStopLearningCommit(once));
    CHECK(leadStopLearningAdjustment(true,true,true)==10);
    const auto savedCount=FakeNvs::writes.size();
    CHECK(leadStopLearningCommit(once));
    CHECK(FakeNvs::writes.size()==savedCount);

    resetLearning(true);
    observeAndFinish(600); observeAndFinish(600);
    FakeNvs::failKey="mirrorLead:lvi";
    LeadStopLearningBatch failed;
    leadStopLearningObserve(failed,true,true,true,2600,2000);
    CHECK(!leadStopLearningCommit(failed));
    CHECK(leadStopLearningAdjustment(true,true,true)==0);
    CHECK(leadStopLearningBegin()); // old streak=2 and old adjustment survive together
    FakeNvs::failKey.clear();
    observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true)==10);

    // AP saves next-boot setting without changing live behavior or deleting data.
    CHECK(leadStopLearningSaveEnabledSetting(false));
    CHECK(leadStopLearningIsEnabled());
    FakeNvs::accesses.clear();
    CHECK(leadStopLearningBegin());
    CHECK(!leadStopLearningIsEnabled());
    CHECK(leadStopLearningAdjustment(true,true,true)==0);
    for(const auto &access:FakeNvs::accesses)
      CHECK(access.find("mirrorLead")==std::string::npos);
    FakeNvs::writes.clear(); FakeNvs::accesses.clear();
    observeAndFinish(600);
    CHECK(FakeNvs::accesses.empty() && FakeNvs::writes.empty());
    CHECK(leadStopLearningSaveEnabledSetting(true));
    CHECK(!leadStopLearningIsEnabled());
    CHECK(leadStopLearningBegin());
    CHECK(leadStopLearningAdjustment(true,true,true)==10);
    FakeNvs::failKey="mirrorLearnCfg:enabled";
    CHECK(!leadStopLearningSaveEnabledSetting(false));
    bool setting=false; CHECK(leadStopLearningReadEnabledSetting(setting)); CHECK(setting);

    FakeNvs::failKey.clear();
    // Existing streak from an older, higher trigger count remains usable.
    LearningRecord previousConfig;
    previousConfig.streak=4;
    CHECK(saveRecord(2,previousConfig));
    CHECK(leadStopLearningBegin());
    observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true)==10);

    LearningRecord high;
    high.adjustmentMv=INT32_MAX-5;
    CHECK(saveRecord(2,high));CHECK(leadStopLearningBegin());
    for(int i=0;i<3;++i) observeAndFinish(600);
    CHECK(leadStopLearningAdjustment(true,true,true)==INT32_MAX);
    high.adjustmentMv=INT32_MIN+5;
    CHECK(saveRecord(2,high));CHECK(leadStopLearningBegin());
    for(int i=0;i<3;++i) observeAndFinish(-600);
    CHECK(leadStopLearningAdjustment(true,true,true)==INT32_MIN);

    FakeNvs::data["mirrorLead"]["lvi"]={1,2,3};
    CHECK(!leadStopLearningBegin());
    CHECK(!leadStopLearningIsEnabled());
    CHECK(leadStopLearningAdjustment(true,true,true)==0);
    // AP lookup distinguishes corruption from zero without enabling learning.
    LeadStopLearningStoredSnapshot view{};
    FakeNvs::writes.clear();
    const auto corruptData = FakeNvs::data;
    CHECK(!leadStopLearningReadStoredSnapshot(view));
    CHECK(!view.valid[2] && view.valid[0] && view.adjustmentMv[0]==0);
    CHECK(FakeNvs::data==corruptData && FakeNvs::writes.empty());
    CHECK(!leadStopLearningIsEnabled());

    resetLearning(false);
    const auto emptyData = FakeNvs::data;
    CHECK(leadStopLearningReadStoredSnapshot(view));
    for (unsigned i=0;i<LEAD_STOP_LEARNING_ITEM_COUNT;++i)
      CHECK(view.valid[i] && view.adjustmentMv[i]==0);
    CHECK(FakeNvs::data==emptyData && FakeNvs::writes.empty());

    // Every stored item has a distinct signed value; rendering order is fixed.
    const int32_t values[] = {10,-20,30,-40,50,-60,INT32_MAX,INT32_MIN};
    for (uint8_t i=0;i<LEAD_STOP_LEARNING_ITEM_COUNT;++i) {
      LearningRecord stored{}; stored.adjustmentMv=values[i];
      CHECK(saveRecord(i,stored));
    }
    FakeNvs::writes.clear();
    const auto savedData = FakeNvs::data;
    CHECK(leadStopLearningReadStoredSnapshot(view));
    for (uint8_t i=0;i<LEAD_STOP_LEARNING_ITEM_COUNT;++i)
      CHECK(view.valid[i] && view.adjustmentMv[i]==values[i]);
    CHECK(!leadStopLearningIsEnabled());
    CHECK(leadStopLearningAdjustment(true,true,true)==0);
    CHECK(FakeNvs::data==savedData && FakeNvs::writes.empty());
    CHECK(leadStopLearningSaveEnabledSetting(true));
    CHECK(leadStopLearningBegin());
    CHECK(leadStopLearningReadStoredSnapshot(view));
    CHECK(leadStopLearningAdjustment(true,true,true)==30);
    CHECK(view.adjustmentMv[2]==30);

    LearningRecord invalid{}; invalid.version=999;
    CHECK(saveRecord(0,invalid));
    invalid=LearningRecord{}; invalid.reserved=1; CHECK(saveRecord(1,invalid));
    invalid=LearningRecord{}; invalid.streak=255; CHECK(saveRecord(2,invalid));
    FakeNvs::writes.clear();
    CHECK(!leadStopLearningReadStoredSnapshot(view));
    CHECK(!view.valid[0] && !view.valid[1] && !view.valid[2]);
    CHECK(view.valid[3] && view.adjustmentMv[3]==-40);
    CHECK(leadStopLearningAdjustment(true,true,true)==30); // live RAM untouched
    CHECK(FakeNvs::writes.empty());
    std::cout << "All learning persistence/flag/streak/AP-view tests passed\n";
  } catch(const std::exception &e) {
    std::cerr << e.what() << '\n'; return 1;
  }
}
