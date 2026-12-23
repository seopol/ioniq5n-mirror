#include <vector>
#include <cstdio>
#include <cstdlib>
#include "fixture.h"
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return 1;}}while(0)
int main(){
  using namespace auto_tune;
  for(bool up:{false,true}) {
    std::vector<Sample> d;
    const int64_t first=2140000,last=3260000;
    for(int64_t t=0;t<=last+POST_US+20000;t+=20000){
      int v=1500;
      if(t>=first && t<last)v+=static_cast<int>((t-first)*100/(last-first));
      else if(t>=last)v+=100+static_cast<int>((t-last<240000?t-last:240000)*80/240000);
      if(!up)v=3000-v;
      v+=static_cast<int>((t/20000)%3)-1;
      d.push_back({t,static_cast<uint16_t>(v)});
    }
    Measurement m{};
    CHECK(analyze(d.data(),d.size(),0,first,last,up,280000,true,m)==Error::None);
    CHECK(m.finalMv==(up?1680:1320));CHECK(m.leadMv>=78 && m.leadMv<=82);
    CHECK(m.settleUs>=220000 && m.settleUs<=260000);
    auto isolated=d;for(auto &p:isolated)if(p.atUs==last+1100000)p.mv+=15;
    CHECK(analyze(isolated.data(),isolated.size(),0,first,last,up,280000,true,m)==Error::None);
    CHECK(m.settleUs>=220000 && m.settleUs<=260000);
    auto missing=d;missing.erase(missing.begin()+140,missing.begin()+145);
    CHECK(analyze(missing.data(),missing.size(),0,first,last,up,280000,true,m)==Error::DataInsufficient);
    auto noisy=d;for(auto &p:noisy)if(p.atUs<PRE_US)p.mv+=static_cast<uint16_t>((p.atUs/20000)%2?40:0);
    CHECK(analyze(noisy.data(),noisy.size(),0,first,last,up,280000,true,m)==Error::Noise);
    auto plateau=d;for(auto &p:plateau)p.mv=1500;
    CHECK(analyze(plateau.data(),plateau.size(),0,first,last,up,280000,true,m)!=Error::None);
    auto drift=d;for(auto &p:drift)if(p.atUs>=last+900000)p.mv+=static_cast<uint16_t>((p.atUs-last-900000)/20000);
    CHECK(analyze(drift.data(),drift.size(),0,first,last,up,280000,true,m)==Error::FinalUnstable);
    // Passenger packet loss concentrated in one 200ms slice: enough overall data.
    auto radio=d;
    const auto finalStart=last+POST_US-FINAL_US;
    for(auto it=radio.begin();it!=radio.end();){
      const auto elapsed=it->atUs-finalStart;
      if(elapsed==20000 || elapsed==40000 || elapsed==60000 || elapsed==340000)it=radio.erase(it);
      else {if(elapsed==80000)++it->atUs; ++it;}
    }
    CHECK(analyze(radio.data(),radio.size(),0,first,last,up,280000,true,m)==Error::DataInsufficient);
    CHECK(analyze(radio.data(),radio.size(),0,first,last,up,280000,true,m,PRE_US,POST_US,false,nullptr,true)==Error::None);
    CHECK(m.diagnostic.finalSamples==27 && m.diagnostic.maxGapMs==81);
    CHECK(analyze(drift.data(),drift.size(),0,first,last,up,280000,true,m,PRE_US,POST_US,false,nullptr,true)==Error::FinalUnstable);
    CHECK(analyze(plateau.data(),plateau.size(),0,first,last,up,280000,true,m,PRE_US,POST_US,false,nullptr,true)==Error::NoMotion);
    CHECK(analyze(missing.data(),missing.size(),0,first,last,up,280000,true,m,PRE_US,POST_US,false,nullptr,true)==Error::None);
    // A real 80ms interpolation gap remains rejected locally, accepted for RF.
    auto txGap=d;
    for(auto it=txGap.begin();it!=txGap.end();){
      if(it->atUs>last-40000 && it->atUs<last+40000)it=txGap.erase(it);else ++it;
    }
    CHECK(analyze(txGap.data(),txGap.size(),0,first,last,up,280000,true,m,PRE_US,POST_US,false,nullptr,true)==Error::None);
    auto gap80=d;gap80.erase(gap80.begin()+130,gap80.begin()+133);
    CHECK(analyze(gap80.data(),gap80.size(),0,first,last,up,280000,true,m)==Error::None);
    auto earlyGap=d;for(size_t i=1;i<earlyGap.size();){if(earlyGap[i].atUs>first-40000 && earlyGap[i].atUs<first+40000)earlyGap.erase(earlyGap.begin()+i);else ++i;}
    CHECK(analyze(earlyGap.data(),earlyGap.size(),0,first,last,up,280000,true,m)==Error::None);
    auto spikes=d;spikes[10].mv+=35;spikes[20].mv+=35;spikes[30].mv+=35;
    CHECK(analyze(spikes.data(),spikes.size(),0,first,last,up,280000,true,m)==Error::None);
    CHECK(m.preMv==1500 && m.diagnostic.preNoiseMv<=2);
    auto critical=d;for(size_t i=1;i<critical.size();){if(critical[i].atUs>last-40000 && critical[i].atUs<last+40000)critical.erase(critical.begin()+i);else ++i;}
    CHECK(analyze(critical.data(),critical.size(),0,first,last,up,280000,true,m)==Error::Timing);
    auto rebound=d;
    for(auto &p:rebound)if(p.atUs>=last+300000 && p.atUs<last+700000)p.mv+=up?30:-30;
    CHECK(analyze(rebound.data(),rebound.size(),0,first,last,up,280000,true,m)==Error::None);
    CHECK(m.settleUs>=700000 && m.diagnostic.maxReverseMv>=28);
    // One quiet TX interval is valid when the post-command response moves.
    auto quiet=d;for(auto &p:quiet)if(p.atUs>=last-280000 && p.atUs<=last)p.mv=up?1600:1400;
    CHECK(analyze(quiet.data(),quiet.size(),0,first,last,up,280000,true,m)==Error::None);
    auto limit=d;for(auto &p:limit)if(p.atUs>=last-560000)p.mv=up?1550:1450;
    CHECK(analyze(limit.data(),limit.size(),0,first,last,up,280000,true,m)==Error::LimitSuspected);
    auto backwards=d;backwards[30].atUs=backwards[29].atUs;
    CHECK(analyze(backwards.data(),backwards.size(),0,first,last,up,280000,true,m)==Error::Timing);
  }
  CHECK(median3(12,1,2)==2 && median3(1,2,12)==2);
  std::puts("PASS settling boundary (both polarities), no confirmation-time inflation, gaps, noise, no motion, drift, timestamp order");
}
