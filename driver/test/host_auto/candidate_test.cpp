#include <iostream>
#include <stdexcept>
#include <limits>
#include "fixture.h"
#define CHECK(x)do{if(!(x))throw std::runtime_error(#x);}while(0)
int main(){
  using namespace auto_tune;
  StoredState s{};s.completedTrials=24;s.completedSegments=12;
  s.candidate=mirrorTuningDefaults();
  const auto before=s.candidate;
  const double repeatLead[]={0.49,0.49,1.49};
  for(unsigned segment=0;segment<12;++segment){
    CHECK(trialVertical(segment)==(segment<6));
    CHECK(trialRepeat(segment)==(segment%6)/2+1);
    CHECK(trialFirstLeft(segment)==((segment/2)%2==0));
    for(unsigned slot=0;slot<10;++slot){
      unsigned side=(((segment/2)%2)?1:0)^(slot%2);
      s.timing[segment*2+side].txUs[slot/2]=1000000+segment*10000000+slot*75000;
    }
    for(unsigned side=0;side<2;++side){
      const unsigned i=segment*2+side,axis=segment<6?1:0;
      const bool increasing=(segment%2)?side==0:side==1;
      const unsigned item=side*4+axis*2+(increasing?0:1);
      auto &r=s.continuousTrials[i];r.available=1;r.txCount=5;
      auto &t=s.timing[i];t.travelMv=152.55;
      t.leadMv=10+item*10+repeatLead[(segment%6)/2];
      t.settleUs=i<12?100501:100497;
    }
  }
  CHECK(calculateCandidate(s));
  CHECK(s.pulseMv==31 && s.candidate.initialSkipMv==55);
  CHECK(s.candidate.noCorrectionMv==15 && s.candidate.twoFrameMv==46);
  CHECK(s.candidate.overshootMv==15 && s.candidate.undershootMv==15 && s.candidate.learningStepMv==8);
  CHECK(s.candidate.initialSettleMs==120); // Raw mean 100.499 ms + 20; never per-row rounding/max.
  for(unsigned side=0;side<2;++side)for(unsigned axis=0;axis<2;++axis){
    unsigned item=side*4+axis*2;
    CHECK(s.candidate.leadStop[side][axis].increasingMv==11+item*10);
    CHECK(s.candidate.leadStop[side][axis].decreasingMv==21+item*10);
  }
  CHECK(s.candidate.slotMs==before.slotMs && s.candidate.correctionSettleMs==before.correctionSettleMs &&
        s.candidate.learningStreak==before.learningStreak);
  auto bad=s;bad.timing[0].travelMv=std::numeric_limits<double>::infinity();CHECK(!calculateCandidate(bad));
  bad=s;bad.timing[0].travelMv=1e200;CHECK(!calculateCandidate(bad));
  bad=s;bad.timing[0].leadMv=-1;CHECK(!calculateCandidate(bad));
  bad=s;bad.timing[0].txUs[2]=bad.timing[0].txUs[1];CHECK(!calculateCandidate(bad));
  bad=s;bad.continuousTrials[0].txCount=4;CHECK(!calculateCandidate(bad));
  bad=s;bad.completedTrials=23;CHECK(!calculateCandidate(bad));
  bad=s;bad.completedSegments=11;CHECK(!calculateCandidate(bad));
  bad=s;for(auto &t:bad.timing)t.travelMv=1;CHECK(!calculateCandidate(bad) && bad.invalidTuningField==1);
  bad=s;for(auto &t:bad.timing)t.settleUs=2000000;CHECK(!calculateCandidate(bad) && bad.invalidTuningField==3);
  std::cout<<"PASS candidate: 24 raw inputs, mean + 20 ms, final-only rounding, eight 3-run means, validation\n";
}
