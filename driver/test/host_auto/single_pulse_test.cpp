#include <vector>
#include <iostream>
#include <stdexcept>
#include "fixture.h"
#define CHECK(x) do{if(!(x))throw std::runtime_error(#x);}while(0)
using namespace auto_tune;
constexpr int64_t baselineEnd=1500000, tx=1700000;
std::vector<Sample> windows(int shift,int noise=0) {
  std::vector<Sample> data;
  for(unsigned window=0;window<2;++window)
    for(int i=0;i<=30;++i) {
      const int64_t start=window?tx+PULSE_POST_US-FINAL_US:baselineEnd-FINAL_US;
      data.push_back({start+i*20000,static_cast<uint16_t>(1500+(window?shift:0)+(i%2?noise:-noise))});
    }
  return data;
}
Error evaluate(std::vector<Sample> data,PulseReading &reading) {
  return analyzeSinglePulse(data.data(),data.size(),baselineEnd,tx,true,reading);
}
int main() {
 try {
  PulseReading r{};
  CHECK(evaluate(windows(6,10),r)==Error::None);
  CHECK(r.preNoiseMv==20 && r.finalNoiseMv==20 && r.travelMilliMv==6000);
  CHECK(r.confidenceMilliMv<6000 && r.preSamples==31 && r.finalSamples==31);
  // The windows contain no sample at the TX instant or along the motion path.
  CHECK(evaluate(windows(1),r)==Error::None && r.travelMv==1);
  CHECK(evaluate(windows(0),r)==Error::NoMotion);
  CHECK(evaluate(windows(0,10),r)==Error::Uncertain);
  CHECK(evaluate(windows(-6,10),r)==Error::WrongDirection);
  auto preDrift=windows(6);
  for(unsigned i=0;i<31;++i)preDrift[i].mv+=i;
  CHECK(evaluate(preDrift,r)==Error::PreUnstable);
  auto finalDrift=windows(6);
  for(unsigned i=31;i<62;++i)finalDrift[i].mv+=i-31;
  CHECK(evaluate(finalDrift,r)==Error::FinalUnstable);
  auto missing=windows(6);missing.erase(missing.begin(),missing.begin()+12);
  CHECK(evaluate(missing,r)==Error::DataInsufficient && r.preSamples==19);
  auto gap=windows(6);gap.erase(gap.begin()+8,gap.begin()+12);
  CHECK(evaluate(gap,r)==Error::DataInsufficient);
  auto bound=windows(6);bound[0].mv=50;
  CHECK(evaluate(bound,r)==Error::Bounds);
  PulseReading a{},b{};
  a.travelMilliMv=6000;b.travelMilliMv=7000;
  a.confidenceMilliMv=b.confidenceMilliMv=500;
  CHECK(validatePulseRepeats(a,b)==Error::None);
  b.travelMilliMv=12000;
  CHECK(validatePulseRepeats(a,b)==Error::RepeatInconsistent);
  std::cout<<"PASS dedicated single pulse: overlapping raw noise, small reliable motion, zero, uncertainty, direction, drift, missing data, bounds, repeat consistency\n";
 } catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
