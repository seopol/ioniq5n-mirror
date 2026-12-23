#include "auto_tune.h"
#include "auto_tune_hooks.h"
#include "../communication/can_bus.h"
#include "../sensors/mirror_sensors.h"
#include "../control/mirror_can_commands.h"
#include "../control/mirror_direction.h"
#include <Preferences.h>
#include <nvs.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <atomic>
#include <new>
#include <stdlib.h>
#include <math.h>
#include <limits.h>
#include <string.h>

// ============================================================================
// 1. 시험 설정과 RAM에만 보관하는 측정값
// ============================================================================
constexpr uint32_t AUTO_TUNE_WAIT_P_MS = 30000;
constexpr uint32_t AUTO_TUNE_GEAR_STALE_MS = 800;
constexpr uint32_t AUTO_TUNE_TOTAL_MS = 360000;
constexpr uint32_t AUTO_TUNE_SENSOR_STALE_US = 100000;
constexpr uint8_t PASSENGER_SENSOR_RETRIES = 3;
constexpr float AUTO_TUNE_MAX_TEMP_C = 90.0f;

namespace auto_tune {
struct Sample {
  int64_t atUs;
  uint16_t mv;
};

struct Measurement {
  uint16_t finalMv = 0, preMv = 0, leadMv = 0, travelMv = 0, noiseMv = 0;
  uint32_t settleUs = 0;
  int32_t signedTravelMv = 0;
  double travelMvExact = 0, leadMvExact = 0;
  ContinuousReading diagnostic{};
};

constexpr size_t SAMPLE_CAPACITY = 768;
constexpr int64_t PRE_US = 1500000, POST_US = 1500000, FINAL_US = 600000;
constexpr int64_t PULSE_INITIAL_US = 1500000, PULSE_POST_US = 3000000;
static_assert(SAMPLE_CAPACITY >= (PRE_US + 10LL * 500000 + POST_US + 1000000 +
                                  AUTO_TUNE_RIGHT_MAX_AGE_US + 60000) /
                                         (MIRROR_SENSOR_ACTIVE_PERIOD_MS * 1000) +
                                     2,
              "Paired capture must fit the maximum slot and extended observation");
}

// ============================================================================
// 2. 전압 분석 및 안정화 시간 계산
// ============================================================================
namespace auto_tune {
namespace {
constexpr double PULSE_CONFIDENCE_FACTOR = 3.0;
constexpr double PULSE_RESOLUTION_MV = 0.5;
constexpr double PULSE_DRIFT_FLOOR_MV = 2.0;

struct Stats {
  uint64_t sum = 0;
  size_t count = 0;
  uint16_t lo = UINT16_MAX, hi = 0, secondLo = UINT16_MAX, secondHi = 0;

  void add(uint16_t v) {
    sum += v;
    ++count;
    if (v <= lo) {
      secondLo = lo;
      lo = v;
    } else if (v < secondLo)
      secondLo = v;
    if (v >= hi) {
      secondHi = hi;
      hi = v;
    } else if (v > secondHi)
      secondHi = v;
  }

  uint16_t mean() const {
    return count ? static_cast<uint16_t>((sum + count / 2) / count) : 0;
  }
};

uint32_t distance(int a, int b) {
  return a > b ? a - b : b - a;
}

bool at(const Sample *d, size_t n, int64_t time, uint16_t &value, int64_t maxGapUs = 60000) {
  for (size_t i = 1; i < n; ++i)
    if (d[i - 1].atUs <= time && d[i].atUs >= time) {
      const auto gap = d[i].atUs - d[i - 1].atUs;
      if (gap <= 0 || gap > maxGapUs)
        return false;
      const int64_t delta = static_cast<int>(d[i].mv) - d[i - 1].mv;
      const int64_t result = d[i - 1].mv + delta * (time - d[i - 1].atUs) / gap;
      value = static_cast<uint16_t>(result);
      return true;
    }
  return false;
}

bool atExact(const Sample *d, size_t n, int64_t time, double &value, int64_t maxGapUs) {
  for (size_t i = 1; i < n; ++i)
    if (d[i - 1].atUs <= time && d[i].atUs >= time) {
      const auto gap = d[i].atUs - d[i - 1].atUs;
      if (gap <= 0 || gap > maxGapUs)
        return false;
      value =
          d[i - 1].mv + (static_cast<double>(d[i].mv) - d[i - 1].mv) * (time - d[i - 1].atUs) / gap;
      return true;
    }
  return false;
}
}

uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) {
    auto t = a;
    a = b;
    b = t;
  }
  if (b > c) {
    auto t = b;
    b = c;
    c = t;
  }
  return a > b ? a : b;
}

namespace {
// 20 mV 잡음 상한을 유지하면서 분위수로 일시적인 ADC 이상값을 걸러낸다.
struct ContinuousWindow {
  static constexpr size_t capacity = PRE_US / (MIRROR_SENSOR_ACTIVE_PERIOD_MS * 1000) + 2;
  uint16_t values[capacity]{};
  size_t count = 0;
  uint16_t mean = 0, width = 0, drift = 0;
  double exactMean = 0;

  void add(uint16_t v) {
    if (count < capacity)
      values[count++] = v;
  }

  void summarize() {
    if (!count)
      return;
    // 설정된 활성 샘플링 주기에서 분석 구간은 최대 1.5초이다.
    for (size_t i = 1; i < count; ++i) {
      auto v = values[i];
      size_t j = i;
      while (j && values[j - 1] > v) {
        values[j] = values[j - 1];
        --j;
      }
      values[j] = v;
    }
    const size_t trim = count / 20;
    width = values[count - 1 - trim] - values[trim];
    uint32_t sum = 0;
    for (size_t i = trim; i < count - trim; ++i)
      sum += values[i];
    exactMean = static_cast<double>(sum) / (count - 2 * trim);
    mean = static_cast<uint16_t>((sum + (count - 2 * trim) / 2) / (count - 2 * trim));
  }
};

size_t minimumSamples(int64_t duration, bool passenger = false) {
  const int64_t expected = duration / (MIRROR_SENSOR_ACTIVE_PERIOD_MS * 1000);
  return static_cast<size_t>(passenger ? expected * 7 / 10 : expected * 4 / 5);
}
}

Error analyze(const Sample *d, size_t n, int64_t start, int64_t firstTx, int64_t lastTx,
              bool increasing, uint32_t period, bool five, Measurement &o, int64_t preUs = PRE_US,
              int64_t postUs = POST_US, bool finalPreWindow = false,
              const int64_t *txTimes = nullptr, bool passengerContinuous = false) {
  o = Measurement{};
  auto &r = o.diagnostic;
  r.available = 1;
  r.observationMs = postUs / 1000;
  auto fail = [&](Error e) {
    r.error = e;
    return e;
  };
  if (!d || n < 10)
    return fail(Error::DataInsufficient);
  const int64_t preStart = finalPreWindow ? start + preUs - FINAL_US : start;
  const int64_t preEnd = start + preUs, finalStart = lastTx + postUs - FINAL_US,
                finalEnd = lastTx + postUs;
  // 마지막 무선 수신 구간을 전반부와 후반부로 나눠 전압 변화를 확인한다.
  // 패킷이 연달아 누락돼도 평균 계산에는 전체 구간의 요건을 유지한다.
  const int64_t driftWindowUs = passengerContinuous ? FINAL_US / 2 : 200000;
  const size_t driftMinimum = passengerContinuous
                                  ? minimumSamples(FINAL_US, passengerContinuous) / 4
                                  : minimumSamples(driftWindowUs, passengerContinuous);
  const int64_t maximumGapUs = passengerContinuous ? AUTO_TUNE_RIGHT_MAX_GAP_US : 100000;
  const int64_t boundaryGapUs = passengerContinuous ? AUTO_TUNE_RIGHT_MAX_GAP_US : 60000;
  const int64_t txGapUs = passengerContinuous ? AUTO_TUNE_RIGHT_TX_GAP_US : 60000;
  ContinuousWindow pre, final, earlyPre, latePre, earlyFinal, lateFinal;
  size_t tailCount = 0, totalCount = 0;
  int64_t maxGap = 0;
  for (size_t i = 0; i < n; ++i) {
    if (d[i].mv < 100 || d[i].mv > 3100)
      return fail(Error::Bounds);
    if (i) {
      const auto gap = d[i].atUs - d[i - 1].atUs;
      if (gap <= 0)
        return fail(Error::Timing);
      if (gap > maxGap)
        maxGap = gap;
    }
    const auto t = d[i].atUs;
    if (t >= preStart && t < preEnd) {
      pre.add(d[i].mv);
      if (t < preStart + (preEnd - preStart) / 3)
        earlyPre.add(d[i].mv);
      if (t >= preEnd - (preEnd - preStart) / 3)
        latePre.add(d[i].mv);
    }
    if (t >= finalStart && t <= finalEnd) {
      final.add(d[i].mv);
      if (t < finalStart + driftWindowUs)
        earlyFinal.add(d[i].mv);
      if (t >= finalEnd - driftWindowUs)
        lateFinal.add(d[i].mv);
    }
    if (t >= lastTx && t <= finalEnd)
      ++tailCount;
    if (t >= start && t <= finalEnd)
      ++totalCount;
  }
  pre.summarize();
  final.summarize();
  earlyPre.summarize();
  latePre.summarize();
  earlyFinal.summarize();
  lateFinal.summarize();
  r.preMv = o.preMv = pre.mean;
  r.finalMv = o.finalMv = final.mean;
  r.preNoiseMv = pre.width;
  r.finalNoiseMv = final.width;
  r.noiseMv = o.noiseMv = pre.width > final.width ? pre.width : final.width;
  r.preDriftMv = distance(earlyPre.mean, latePre.mean);
  r.finalDriftMv = distance(earlyFinal.mean, lateFinal.mean);
  r.preSamples = pre.count;
  r.finalSamples = final.count;
  r.maxGapMs = static_cast<uint16_t>((maxGap + 999) / 1000);
  const size_t expected =
      static_cast<size_t>((finalEnd - start) / (MIRROR_SENSOR_ACTIVE_PERIOD_MS * 1000)) + 1;
  r.missingPermille =
      expected > totalCount ? static_cast<uint16_t>((expected - totalCount) * 1000 / expected) : 0;
  const int sign = increasing ? 1 : -1;
  const int travel = (static_cast<int>(final.mean) - pre.mean) * sign;
  o.travelMvExact = (final.exactMean - pre.exactMean) * sign;
  r.travelMv = static_cast<int16_t>(travel);
  o.signedTravelMv = travel;
  r.motionThresholdMv = 2 * o.noiseMv + 5;
  r.settleBandMv = final.width / 2 + 2;
  // 이후 품질 검사에서 시험이 탈락해도 계산 가능한 진단값은 보존한다.
  uint16_t diagnosticTx = 0;
  if (lastTx >= firstTx && firstTx >= preEnd && at(d, n, lastTx, diagnosticTx, txGapUs)) {
    r.txMv = diagnosticTx;
    const int residual = (static_cast<int>(final.mean) - diagnosticTx) * sign;
    r.leadMv = residual > 0 ? residual : 0;
    uint16_t previousTx = 0;
    if (at(d, n, txTimes ? txTimes[3] : lastTx - period, previousTx, maximumGapUs))
      r.lastIntervalMv = (static_cast<int>(diagnosticTx) - previousTx) * sign;
    int extreme = diagnosticTx;
    for (size_t i = 0; i < n; ++i)
      if (d[i].atUs >= lastTx && d[i].atUs <= finalEnd) {
        const int v = (i && i + 1 < n) ? median3(d[i - 1].mv, d[i].mv, d[i + 1].mv) : d[i].mv;
        if (v * sign > extreme * sign)
          extreme = v;
        const int reverse = (extreme - v) * sign;
        if (reverse > r.maxReverseMv)
          r.maxReverseMv = reverse;
      }
  }
  if (firstTx < preEnd || lastTx < firstTx)
    return fail(Error::Timing);
  if (maxGap > maximumGapUs || pre.count < minimumSamples(preEnd - preStart, passengerContinuous) ||
      final.count < minimumSamples(FINAL_US, passengerContinuous) ||
      tailCount < minimumSamples(postUs, passengerContinuous) ||
      earlyPre.count < minimumSamples((preEnd - preStart) / 3, passengerContinuous) ||
      latePre.count < minimumSamples((preEnd - preStart) / 3, passengerContinuous) ||
      earlyFinal.count < driftMinimum || lateFinal.count < driftMinimum ||
      d[0].atUs > start + boundaryGapUs || d[n - 1].atUs < finalEnd - boundaryGapUs)
    return fail(Error::DataInsufficient);
  if (pre.width > 20)
    return fail(Error::Noise);
  if (r.preDriftMv > pre.width / 2 + 2)
    return fail(Error::PreUnstable);
  if (final.width > 20 || r.finalDriftMv > final.width / 2 + 2)
    return fail(Error::FinalUnstable);
  if (travel < -static_cast<int>(o.noiseMv + 2))
    return fail(Error::WrongDirection);
  if (travel < r.motionThresholdMv)
    return fail(Error::NoMotion);
  o.travelMv = travel;
  uint16_t txVoltage = 0;
  if (!at(d, n, lastTx, txVoltage, txGapUs))
    return fail(Error::Timing);
  r.txMv = txVoltage;
  const int residual = (static_cast<int>(final.mean) - txVoltage) * sign;
  r.leadMv = o.leadMv = residual > 0 ? residual : 0;
  double exactTx = 0;
  if (!atExact(d, n, lastTx, exactTx, txGapUs))
    return fail(Error::Timing);
  o.leadMvExact = fmax(0.0, (final.exactMean - exactTx) * sign);
  // 한 구간의 정체만으로는 판단하기 어렵다. 마지막 두 구간이 모두 정체되고 명령 후에도
  // 움직임이 없으면 기계적 한계에 닿았을 수 있으므로 해당 선행 정지량을 채택하지 않는다.
  if (five) {
    uint16_t v[5]{};
    unsigned reverseRuns = 0;
    for (unsigned j = 0; j < 5; ++j) {
      const int64_t t = txTimes ? txTimes[j] : lastTx - (4 - j) * static_cast<int64_t>(period);
      if (!at(d, n, t, v[j], j == 4 ? txGapUs : maximumGapUs))
        return fail(Error::Timing);
      if (j) {
        const int delta = (static_cast<int>(v[j]) - v[j - 1]) * sign;
        if (delta < -static_cast<int>(o.noiseMv + 5))
          ++reverseRuns;
        else
          reverseRuns = 0;
        if (reverseRuns >= 2)
          return fail(Error::WrongDirection);
      }
    }
    r.txCount = 5;
    r.lastIntervalMv = (static_cast<int>(v[4]) - v[3]) * sign;
    const int quiet = pre.width + 2;
    if (abs(static_cast<int>(v[4]) - v[3]) <= quiet &&
        abs(static_cast<int>(v[3]) - v[2]) <= quiet && residual <= quiet)
      return fail(Error::LimitSuspected);
  }
  int extreme = txVoltage;
  int64_t stableStart = 0, previous = 0;
  bool hasStable = false;
  // 한쪽 경계를 세 번 통과하는 것만으로는 부족하며 관찰 종료까지 조건을 유지해야 한다.
  // 이상값은 바로 앞뒤 샘플이 모두 범위 안에 있을 때만 무시한다.
  for (size_t i = 0; i < n; ++i)
    if (d[i].atUs >= lastTx && d[i].atUs <= finalEnd) {
      int v = d[i].mv;
      if (i && i + 1 < n && abs(v - static_cast<int>(final.mean)) > r.settleBandMv &&
          abs(static_cast<int>(d[i - 1].mv) - final.mean) <= r.settleBandMv &&
          abs(static_cast<int>(d[i + 1].mv) - final.mean) <= r.settleBandMv &&
          d[i].atUs - d[i - 1].atUs <= 60000 && d[i + 1].atUs - d[i].atUs <= 60000)
        v = median3(d[i - 1].mv, d[i].mv, d[i + 1].mv);
      const int directional = v * sign;
      if (directional > extreme * sign)
        extreme = v;
      const int reversal = (extreme - v) * sign;
      if (reversal > r.maxReverseMv)
        r.maxReverseMv = reversal;
      const bool inside = abs(v - static_cast<int>(final.mean)) <= r.settleBandMv;
      if (!inside ||
          (previous && d[i].atUs - previous > (passengerContinuous ? maximumGapUs : 60000))) {
        hasStable = false;
        stableStart = 0;
      }
      if (inside && !hasStable) {
        stableStart = d[i].atUs;
        hasStable = true;
      }
      previous = d[i].atUs;
    }
  if (!hasStable || previous - stableStart < 200000 || previous < finalEnd - boundaryGapUs)
    return fail(Error::Unstable);
  o.settleUs = static_cast<uint32_t>(stableStart - lastTx);
  r.settleMs = (o.settleUs + 999) / 1000;
  return fail(Error::None);
}

namespace {
// 100 ms 구간 평균 6개를 사용해 서로 연관된 20 ms 샘플의 영향을 줄인다.
// 불확실성은 원시값의 최대·최소 차이 대신 구간 평균의 변동으로 계산한다.
struct PulseWindow {
  Stats raw{}, blocks[6]{};
  int64_t first = 0, last = 0;
  bool gap = false;
  double mean = 0, variance = 0, stddev = 0, drift = 0, driftLimit = 0, sumSquares = 0;

  void add(int64_t atUs, uint16_t mv, int64_t start) {
    if (raw.count && (atUs <= last || atUs - last > 60000))
      gap = true;
    if (!raw.count)
      first = atUs;
    last = atUs;
    raw.add(mv);
    sumSquares += static_cast<double>(mv) * mv;
    const size_t block = static_cast<size_t>((atUs - start) / 100000);
    blocks[block < 6 ? block : 5].add(mv);
  }

  bool summarize(int64_t start, int64_t end) {
    if (raw.count)
      mean = static_cast<double>(raw.sum) / raw.count;
    if (raw.count > 1)
      stddev = sqrt(fmax(0.0, (sumSquares - raw.count * mean * mean) / (raw.count - 1)));
    if (raw.count < 21 || gap || first > start + 60000 || last < end - 60000)
      return false;
    double blockMean[6]{}, average = 0;
    for (unsigned i = 0; i < 6; ++i) {
      if (blocks[i].count < 2)
        return false;
      blockMean[i] = static_cast<double>(blocks[i].sum) / blocks[i].count;
      average += blockMean[i] / 6;
    }
    double slope = 0;
    for (unsigned i = 0; i < 6; ++i) {
      const double difference = blockMean[i] - average;
      variance += difference * difference / 5;
      slope += (i - 2.5) * difference / 17.5;
    }
    double residual = 0;
    for (unsigned i = 0; i < 6; ++i) {
      const double error = blockMean[i] - average - slope * (i - 2.5);
      residual += error * error;
    }
    drift = fabs(slope) * 5;
    driftLimit =
        fmax(PULSE_DRIFT_FLOOR_MV, PULSE_CONFIDENCE_FACTOR * sqrt(residual / 4 / 17.5) * 5);
    return true;
  }
};
}

Error analyzeSinglePulse(const Sample *data, size_t count, int64_t preEndUs, int64_t txUs,
                         bool increasing, PulseReading &out) {
  out.available = 1;
  out.preEndUs = preEndUs;
  out.diagnosticsValid = 1;
  const int64_t finalEnd = txUs + PULSE_POST_US;
  const int64_t preStart = preEndUs - FINAL_US, finalStart = finalEnd - FINAL_US;
  PulseWindow pre{}, final{};
  bool bounds = false;
  for (size_t i = 0; i < count; ++i) {
    const auto &s = data[i];
    if (s.atUs >= preStart && s.atUs <= preEndUs) {
      pre.add(s.atUs, s.mv, preStart);
      bounds |= s.mv < 100 || s.mv > 3100;
    }
    if (s.atUs >= finalStart && s.atUs <= finalEnd) {
      final.add(s.atUs, s.mv, finalStart);
      bounds |= s.mv < 100 || s.mv > 3100;
    }
  }
  const bool preReady = pre.summarize(preStart, preEndUs);
  const bool finalReady = final.summarize(finalStart, finalEnd);
  out.preSamples = static_cast<uint16_t>(pre.raw.count);
  out.finalSamples = static_cast<uint16_t>(final.raw.count);
  out.preNoiseMv = pre.raw.count ? pre.raw.hi - pre.raw.lo : 0;
  out.finalNoiseMv = final.raw.count ? final.raw.hi - final.raw.lo : 0;
  out.noiseMv = out.preNoiseMv > out.finalNoiseMv ? out.preNoiseMv : out.finalNoiseMv;
  out.preMeanMilliMv = static_cast<uint32_t>(lround(pre.mean * 1000));
  out.finalMeanMilliMv = static_cast<uint32_t>(lround(final.mean * 1000));
  out.preMv = static_cast<uint16_t>(lround(pre.mean));
  out.finalMv = static_cast<uint16_t>(lround(final.mean));
  out.preStdMilliMv = static_cast<uint32_t>(lround(pre.stddev * 1000));
  out.finalStdMilliMv = static_cast<uint32_t>(lround(final.stddev * 1000));
  out.preDriftMilliMv = static_cast<uint32_t>(lround(pre.drift * 1000));
  out.finalDriftMilliMv = static_cast<uint32_t>(lround(final.drift * 1000));
  const double travel = (final.mean - pre.mean) * (increasing ? 1 : -1);
  const double uncertainty = fmax(
      PULSE_RESOLUTION_MV, PULSE_CONFIDENCE_FACTOR * sqrt((pre.variance + final.variance) / 6));
  out.travelMilliMv = static_cast<int32_t>(lround(travel * 1000));
  out.travelMv = static_cast<int16_t>(lround(travel));
  out.confidenceMilliMv = static_cast<uint32_t>(ceil(uncertainty * 1000));
  Error error = Error::None;
  if (!txUs || txUs <= preEndUs)
    error = Error::Timing;
  else if (bounds)
    error = Error::Bounds;
  else if (!preReady || !finalReady)
    error = Error::DataInsufficient;
  else if (pre.drift > pre.driftLimit)
    error = Error::PreUnstable;
  else if (final.drift > final.driftLimit)
    error = Error::FinalUnstable;
  else if (travel < -uncertainty)
    error = Error::WrongDirection;
  else if (fabs(travel) <= uncertainty)
    error = (pre.raw.lo == pre.raw.hi && final.raw.lo == final.raw.hi && pre.raw.lo == final.raw.lo)
                ? Error::NoMotion
                : Error::Uncertain;
  out.error = error;
  return error;
}

Error validatePulseRepeats(PulseReading &first, PulseReading &second) {
  // 독립적인 3시그마 불확실성을 보수적으로 합산한다. 최소 이동량을 강제하지 않고
  // 반복 시험마다 달라지는 액추에이터의 움직임에 25% 여유를 둔다.
  const int32_t largest =
      first.travelMilliMv > second.travelMilliMv ? first.travelMilliMv : second.travelMilliMv;
  const uint32_t limit = first.confidenceMilliMv + second.confidenceMilliMv +
                         static_cast<uint32_t>(largest > 0 ? largest / 4 : 0);
  first.repeatThresholdMilliMv = second.repeatThresholdMilliMv = limit;
  if (static_cast<uint32_t>(abs(first.travelMilliMv - second.travelMilliMv)) > limit) {
    first.error = second.error = Error::RepeatInconsistent;
    return Error::RepeatInconsistent;
  }
  return Error::None;
}
}

// ============================================================================
// 3. 일회성 예약, 결과 저장 및 조정값의 원자적 적용
// ============================================================================
namespace auto_tune {
namespace {
constexpr char NS[] = "mirrorAuto", KEY[] = "state";
constexpr char START_FAILURE_KEY[] = "startFail";

void writeStartFailure(const StartFailure &failure) {
  Preferences p;
  if (!p.begin(NS, false))
    return;
  p.putBytes(START_FAILURE_KEY, &failure, sizeof(failure));
  p.end();
}

void clearStartFailure() {
  Preferences p;
  if (!p.begin(NS, false))
    return;
  if (p.isKey(START_FAILURE_KEY))
    p.remove(START_FAILURE_KEY);
  p.end();
}

struct StoredStateV1 {
  uint32_t version, armed;
  Status status;
  Error error;
  uint32_t completedTrials, pulseMv, maxSettleMs, maxNoiseMv, baseGeneration;
  MirrorTuningLegacy candidate;
  uint32_t checksum;
};

struct StoredStateV6 {
  uint32_t version = 6, armed = 0;
  Status status = Status::None;
  Error error = Error::None;
  uint32_t completedTrials = 0, pulseMv = 0, maxSettleMs = 0, maxNoiseMv = 0, baseGeneration = 0;
  MirrorTuning candidate{};
  uint32_t trialNumber = 0, pulsePhase = 0;
  PulseTrial pulseTrials[4]{};
  ContinuousReading continuousTrials[16]{};
  uint32_t invalidTuningField = 0, checksum = 0;
};

static_assert(sizeof(StoredStateV6) == 1776 && offsetof(StoredStateV6, continuousTrials) ==
                                                   offsetof(StoredState, continuousTrials),
              "Legacy v6 layout");
// 부팅·제어 처리와 AP는 NVS에 동시에 접근하지 않는다. 커진 상태 데이터를
// 5/8 KiB 태스크 스택에 올리지 않도록 이 레코드를 재사용한다.
StoredState stateScratch{};
static_assert(sizeof(StoredStateV1) == 92 && sizeof(PulseReading) == 88 &&
                  sizeof(ContinuousReading) == 60 &&
                  offsetof(StoredState, checksum) + sizeof(uint32_t) == sizeof(StoredState),
              "Auto state layout/version changed");

template <class T> uint32_t stateHash(const T &s) {
  const auto *b = reinterpret_cast<const uint8_t *>(&s);
  uint32_t h = 2166136261U;
  for (size_t i = 0; i < sizeof(s) - sizeof(s.checksum); ++i)
    h = (h ^ b[i]) * 16777619U;
  return h;
}
}

bool readStartFailure(StartFailure &failure) {
  Preferences p;
  if (!p.begin(NS, true))
    return false;
  failure = StartFailure{};
  constexpr size_t oldSize = offsetof(StartFailure, firstOutMv);
  static_assert(oldSize == 32, "Legacy start failure layout changed");
  const size_t size = p.isKey(START_FAILURE_KEY) ? p.getBytesLength(START_FAILURE_KEY) : 0;
  const bool ok = (size == oldSize || size == sizeof(failure)) &&
                  p.getBytes(START_FAILURE_KEY, &failure, size) == size;
  p.end();
  return ok && failure.stage > StartStage::None && failure.stage <= StartStage::Sending;
}

bool readState(StoredState &s) {
  s = StoredState{};
  nvs_handle_t handle = 0;
  const auto result = nvs_open(NS, NVS_READONLY, &handle);
  if (result == ESP_ERR_NVS_NOT_FOUND)
    return true;
  if (result != ESP_OK)
    return false;
  nvs_close(handle);
  Preferences p;
  if (!p.begin(NS, true))
    return false;
  if (!p.isKey(KEY)) {
    p.end();
    return true;
  }
  StoredState &value = s;
  bool ok = false;
  bool legacy = true;
  if (p.getBytesLength(KEY) == sizeof(StoredStateV1)) {
    StoredStateV1 old{};
    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.version == 1 &&
         old.checksum == stateHash(old);
    if (ok) {
      value.armed = old.armed;
      value.status = old.status;
      value.error = old.error;
      value.completedTrials = old.completedTrials;
      value.pulseMv = old.pulseMv;
      value.maxSettleMs = old.maxSettleMs;
      value.maxNoiseMv = old.maxNoiseMv;
      value.baseGeneration = old.baseGeneration;
      value.candidate = mirrorTuningDefaults();
      memcpy(&value.candidate, &old.candidate, sizeof(old.candidate));
      value.checksum = stateHash(value);
    }
  } else if (p.getBytesLength(KEY) == 96) {
    struct LegacyV2 {
      uint32_t words[23];
      uint32_t checksum;
    } old{};

    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.words[0] == 2 &&
         old.checksum == stateHash(old);
    if (ok) {
      memcpy(static_cast<void *>(&value), &old, sizeof(old.words));
      value.version = 7;
      value.checksum = stateHash(value);
    }
  } else if (p.getBytesLength(KEY) == 100) {
    struct LegacyV3 {
      uint32_t words[24];
      uint32_t checksum;
    } old{};

    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.words[0] == 3 &&
         old.checksum == stateHash(old);
    if (ok) {
      memcpy(static_cast<void *>(&value), &old, sizeof(old.words));
      value.version = 7;
      value.checksum = stateHash(value);
    }
  } else if (p.getBytesLength(KEY) == 232) {
    struct OldReading {
      uint32_t available;
      int16_t travelMv;
      uint16_t preMv, finalMv, noiseMv;
      Error error;
    };

    struct OldTrial {
      OldReading preparation, measurement;
    };

    struct LegacyV4 {
      uint32_t prefix[25];
      OldTrial pulses[4];
      uint32_t checksum;
    } old{};

    static_assert(sizeof(LegacyV4) == 232, "Legacy automatic state");
    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.prefix[0] == 4 &&
         old.checksum == stateHash(old);
    if (ok) {
      memcpy(static_cast<void *>(&value), old.prefix, sizeof(old.prefix));
      for (unsigned i = 0; i < 4; ++i) {
        memcpy(&value.pulseTrials[i].preparation, &old.pulses[i].preparation, sizeof(OldReading));
        memcpy(&value.pulseTrials[i].measurement, &old.pulses[i].measurement, sizeof(OldReading));
      }
      value.version = 7;
      value.checksum = stateHash(value);
    }
  } else if (p.getBytesLength(KEY) == 1008) {
    struct OldContinuous {
      uint16_t leadMv, noiseMv;
      uint32_t settleMs, available;
    };

    struct LegacyV5 {
      uint32_t prefix[25];
      PulseTrial pulses[4];
      OldContinuous continuous[16];
      uint32_t invalidField, checksum;
    } old{};

    static_assert(sizeof(LegacyV5) == 1008, "Legacy v5 layout");
    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.prefix[0] == 5 &&
         old.checksum == stateHash(old);
    if (ok) {
      memcpy(static_cast<void *>(&value), old.prefix, sizeof(old.prefix));
      memcpy(value.pulseTrials, old.pulses, sizeof(old.pulses));
      for (unsigned i = 0; i < 16; ++i) {
        auto &r = value.continuousTrials[i];
        const auto &v = old.continuous[i];
        r.leadMv = v.leadMv;
        r.noiseMv = v.noiseMv;
        r.settleMs = v.settleMs;
        r.available = v.available;
      }
      value.invalidTuningField = old.invalidField;
      value.version = 7;
      value.checksum = stateHash(value);
    }
  } else if (p.getBytesLength(KEY) == sizeof(StoredStateV6)) {
    StoredStateV6 old{};
    ok = p.getBytes(KEY, &old, sizeof(old)) == sizeof(old) && old.version == 6 &&
         old.checksum == stateHash(old);
    if (ok) {
      memcpy(static_cast<void *>(&value), &old, offsetof(StoredStateV6, continuousTrials));
      memcpy(value.continuousTrials, old.continuousTrials, sizeof(old.continuousTrials));
      value.invalidTuningField = old.invalidTuningField;
    }
  } else {
    legacy = false;
    ok = p.getBytesLength(KEY) == sizeof(value) &&
         p.getBytes(KEY, &value, sizeof(value)) == sizeof(value);
  }
  p.end();
  if (ok && legacy) {
    value.version = 7;
    value.format = ResultFormat::Sequential;
    value.checksum = stateHash(value);
  }
  if (!ok || value.version != 7 || value.armed > 1 || static_cast<uint32_t>(value.status) > 7 ||
      static_cast<uint32_t>(value.error) > static_cast<uint32_t>(Error::LimitSuspected) ||
      value.checksum != stateHash(value))
    return false;
  if (value.format != ResultFormat::Sequential && value.format != ResultFormat::Alternating)
    return false;
  if (value.format == ResultFormat::Alternating &&
      (value.trialNumber > SEGMENT_COUNT || value.completedTrials > RESULT_COUNT ||
       value.completedSegments > SEGMENT_COUNT || value.failedMirror > 2))
    return false;
  s = value;
  return true;
}

bool writeState(StoredState &s) {
  s.checksum = stateHash(s);
  Preferences p;
  if (!p.begin(NS, false))
    return false;
  const bool ok = p.putBytes(KEY, &s, sizeof(s)) == sizeof(s);
  p.end();
  return ok;
}

bool setArmed(bool enabled) {
  StoredState &s = stateScratch;
  const bool ok = readState(s);
  if (!ok && enabled)
    return false; // 예약 체크를 직접 해제하면 예약 기록을 복구할 수 있다.
  if (!ok)
    s = StoredState{};
  s.armed = enabled ? 1 : 0;
  if (enabled) {
    s.status = Status::Reserved;
    s.error = Error::None;
  } else if (s.status == Status::Reserved) {
    s.status = Status::None;
    s.error = Error::None;
  }
  if (!writeState(s))
    return false;
  if (enabled)
    clearStartFailure();
  return true;
}

bool consumeArm(bool allowRun, bool &run, bool &serviceAp) {
  run = false;
  serviceAp = false;
  StoredState &s = stateScratch;
  if (!readState(s)) {
    serviceAp = true;
    return false;
  }
  if (s.status == Status::Committing) {
    MirrorTuning actual{};
    uint32_t generation = 0;
    if (!mirrorTuningReadStoredWithGeneration(actual, generation)) {
      serviceAp = true;
      return false;
    }
    const bool applied = s.baseGeneration != UINT32_MAX && generation == s.baseGeneration + 1 &&
                         memcmp(&actual, &s.candidate, sizeof(actual)) == 0;
    const bool failed = s.error == Error::Storage;
    s.status = applied ? Status::Success : (failed ? Status::Failed : Status::Interrupted);
    s.error = applied ? Error::None : (failed ? Error::Storage : Error::Interrupted);
    if (!writeState(s)) {
      serviceAp = true;
      return false;
    }
  } else if (s.status == Status::Running && !s.armed) {
    s.status = Status::Interrupted;
    s.error = Error::Interrupted;
    if (!writeState(s)) {
      serviceAp = true;
      return false;
    }
  }
  if (!s.armed || !allowRun)
    return true;
  s.armed = 0;
  s.status = Status::Running;
  s.error = Error::None;
  s.completedTrials = 0;
  s.trialNumber = 0;
  s.pulsePhase = 0;
  s.format = ResultFormat::Alternating;
  s.completedSegments = 0;
  s.failedMirror = 0;
  for (auto &pulse : s.pulseTrials)
    pulse = PulseTrial{};
  for (auto &reading : s.continuousTrials)
    reading = ContinuousReading{};
  for (auto &timing : s.timing)
    timing = TrialTiming{};
  s.invalidTuningField = 0;
  if (!writeState(s)) {
    serviceAp = true;
    return false;
  }
  if (!readState(s) || s.armed || s.status != Status::Running) {
    serviceAp = true;
    return false;
  }
  run = true;
  return true;
}

bool commitCandidate(StoredState &s) {
  MirrorTuning old{};
  uint32_t generation = 0;
  if (mirrorTuningError(s.candidate) || !mirrorTuningReadStoredWithGeneration(old, generation))
    return false;
  s.baseGeneration = generation;
  s.status = Status::Committing;
  s.armed = 0;
  if (!writeState(s) || !mirrorTuningSaveAuto(s.candidate))
    return false;
  s.status = Status::Success;
  s.error = Error::None;
  // 상태 저장에 실패해도 다음 부팅 때 원자적으로 저장된 조정값의 세대 번호로 복구할 수 있다.
  writeState(s);
  return true;
}
}

// ============================================================================
// 4. 시험 순서, 데이터 생성 콜백, 취소 및 부팅 진입
// ============================================================================
namespace auto_tune {
bool trialVertical(uint32_t segment) {
  return segment < 6;
}

bool trialPositive(uint32_t segment) {
  return (segment & 1U) != 0;
}

bool trialFirstLeft(uint32_t segment) {
  return ((segment / 2) & 1U) == 0;
}

uint32_t trialRepeat(uint32_t segment) {
  return (segment % 6) / 2 + 1;
}

namespace {
enum class Phase { WaitP, WaitActive, Saving, Pre, Sending, Post, Committing, Finishing, Reboot };
portMUX_TYPE captureMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> capturing{false}, passengerTrialActive{false};
Sample *buffer = nullptr; // 이번 실행에만 고정 용량의 데이터 버퍼 두 개를 할당한다.

struct Capture {
  size_t used = 0;
  int64_t firstTx = 0, lastTx = 0, txUs[5]{};
  int64_t postUs = POST_US;
  uint8_t sent = 0;
  Error error = Error::None;
  bool done = false;
  bool sampleTimeFault = false;
};

Capture captures[2]{};
uint16_t measurementRetries[2]{};
Error measurementRetryReason[2]{};
int64_t captureStart = 0, sendDeadlineUs = 0;
bool txExpected = false, captureVertical = true;
MirrorMoveCommand commands[2]{};
Phase phase = Phase::WaitP;
StoredState result{};
int64_t bootUs = 0, phaseUs = 0, activeRequestedUs = 0, terminalUs = 0, lastTempUs = 0;
uint32_t lastManualCount = 0, initialCanFailures = 0, initialBusEpoch = 0;
uint8_t originalLever = 0, trial = 0, passengerRetries = 0;
constexpr int64_t FIRST_TRIAL_SETTLE_US = 3000000, MAX_POST_US = POST_US + 1000000;
int64_t firstTrialReadyAfterUs = 0;
bool originReady = false, pConfirmed = false, boundarySaved = false, startDiagnosticSaved = false;
Error terminalError = Error::None;
StartFailure startFailure{};
bool rechecking = false;
uint32_t recheckSequence = 0;
uint8_t normalReadings = 0, outsideReadings = 0;
int64_t recheckStartedUs = 0;
uint16_t origin[4]{}, excursion[4]{};

bool manual(uint8_t v) {
  switch (static_cast<MirrorMoveCommand>(v)) {
    case MirrorMoveCommand::LeftMirrorUp:
    case MirrorMoveCommand::LeftMirrorDown:
    case MirrorMoveCommand::LeftMirrorLeft:
    case MirrorMoveCommand::LeftMirrorRight:
    case MirrorMoveCommand::RightMirrorUp:
    case MirrorMoveCommand::RightMirrorDown:
    case MirrorMoveCommand::RightMirrorLeft:
    case MirrorMoveCommand::RightMirrorRight:
      return true;
    default:
      return false;
  }
}

bool leftCommand(MirrorMoveCommand c) {
  return c == MirrorMoveCommand::LeftMirrorUp || c == MirrorMoveCommand::LeftMirrorDown ||
         c == MirrorMoveCommand::LeftMirrorLeft || c == MirrorMoveCommand::LeftMirrorRight;
}

MirrorMoveCommand trialCommand(uint32_t segment, unsigned side) {
  const bool positive = trialPositive(segment), left = side == 0;
  if (trialVertical(segment))
    return left
               ? (positive ? MirrorMoveCommand::LeftMirrorUp : MirrorMoveCommand::LeftMirrorDown)
               : (positive ? MirrorMoveCommand::RightMirrorUp : MirrorMoveCommand::RightMirrorDown);
  return left ? (positive ? MirrorMoveCommand::LeftMirrorRight : MirrorMoveCommand::LeftMirrorLeft)
              : (positive ? MirrorMoveCommand::RightMirrorRight
                          : MirrorMoveCommand::RightMirrorLeft);
}

uint16_t channel(const MirrorSensorSnapshot &s, uint8_t i) {
  switch (i) {
    case 0:
      return s.leftHorizontalPositionSensorMv;
    case 1:
      return s.leftVerticalPositionSensorMv;
    case 2:
      return s.rightHorizontalPositionSensorMv;
    default:
      return s.rightVerticalPositionSensorMv;
  }
}

Capture captureSnapshot(unsigned side) {
  portENTER_CRITICAL(&captureMux);
  const Capture c = captures[side];
  portEXIT_CRITICAL(&captureMux);
  return c;
}

void stopCapture() {
  capturing.store(false, std::memory_order_relaxed);
}

void stopTxRecording() {
  portENTER_CRITICAL(&captureMux);
  txExpected = false;
  portEXIT_CRITICAL(&captureMux);
}

void releaseBuffer() {
  stopCapture();
  stopTxRecording();
  portENTER_CRITICAL(&captureMux);
  auto *old = buffer;
  buffer = nullptr;
  portEXIT_CRITICAL(&captureMux);
  delete[] old;
}

void recordTiming(unsigned side, const Capture &c) {
  if (trial >= SEGMENT_COUNT || !result.trialNumber || c.done)
    return;
  auto &r = result.continuousTrials[trial * 2 + side];
  auto &t = result.timing[trial * 2 + side];
  r.txCount = c.sent;
  memcpy(t.txUs, c.txUs, sizeof(t.txUs));
  if (buffer && c.used) {
    const auto *data = buffer + side * SAMPLE_CAPACITY;
    t.firstSampleUs = data[0].atUs;
    t.lastSampleUs = data[c.used - 1].atUs;
  }
  t.radioRetries = passengerRetries;
}

void finish(Error error, int64_t now, uint32_t failedMirror = 0) {
  passengerTrialActive.store(false, std::memory_order_relaxed);
  stopCapture();
  mirrorAutoTuneStop();
  // 진행 중인 마지막 송신의 완료 처리가 끝날 때까지 TX 수집을 유지한다.
  // 실패 진단에도 최종 송신 성공 횟수와 시각을 포함해야 한다.
  result.failedMirror = failedMirror;
  if (error != Error::None) {
    result.error = error;
    result.armed = 0;
    result.status =
        (error == Error::Park || error == Error::User) ? Status::Cancelled : Status::Failed;
    if (!trial) {
      startFailure.error = error;
      startFailure.elapsedMs = (now - bootUs) / 1000;
      startFailure.stage = phase == Phase::WaitP                           ? StartStage::Park
                           : phase == Phase::WaitActive                    ? StartStage::Active
                           : phase == Phase::Saving || phase == Phase::Pre ? StartStage::Baseline
                                                                           : StartStage::Sending;
      startFailure.samples =
          static_cast<uint16_t>(captureSnapshot(0).used + captureSnapshot(1).used);
      startFailure.retries = passengerRetries;
      if (startFailure.requestedFrames)
        startFailure.stage = StartStage::Sending;
    }
  }
  terminalError = error;
  rechecking = false;
  phase = Phase::Finishing;
}

void saveTerminalResult(int64_t now) {
  stopTxRecording();
  if (terminalError != Error::None) {
    if (trial < SEGMENT_COUNT && result.trialNumber)
      for (unsigned side = 0; side < 2; ++side) {
        const auto c = captureSnapshot(side);
        recordTiming(side, c);
        auto &r = result.continuousTrials[trial * 2 + side];
        if (!c.done) {
          r.available = 1;
          r.error = (!result.failedMirror || result.failedMirror == side + 1) ? terminalError
                                                                              : Error::Interrupted;
          r.retryCount = measurementRetries[side];
          r.retryReason = measurementRetryReason[side];
        }
      }
    if (!trial) {
      startFailure.confirmedFrames = captureSnapshot(0).sent + captureSnapshot(1).sent;
      writeStartFailure(startFailure);
    }
    StoredState *diagnostic = &result;
    if (terminalError == Error::Storage && readState(stateScratch) &&
        stateScratch.status == Status::Committing) {
      stateScratch.error = Error::Storage;
      diagnostic = &stateScratch;
    }
    if (!writeState(*diagnostic))
      writeState(*diagnostic); // 같은 최종 기록의 저장을 한 번 재시도한다.
  }
  releaseBuffer();
  phase = Phase::Reboot;
  terminalUs = now;
}

void sampleEvent(bool left, uint16_t h, uint16_t v, int64_t time) {
  const unsigned side = left ? 0 : 1;
  portENTER_CRITICAL(&captureMux);
  auto &c = captures[side];
  if (capturing.load(std::memory_order_relaxed) && buffer && !c.done && time >= captureStart) {
    // 양쪽이 각각 관찰 구간을 두 번 연장할 수 있도록 여유 공간을 확보한다.
    // 무선 연결이 끊기면 연결 협상 시간이 여러 번 초과될 수 있다. 일부 프레임만
    // 송신한 상태에서도 보관할 데이터 양을 제한한다. 긴 공백 후 송신을 재개하면
    // 이미 성공한 명령을 재전송하지 않고 품질 검사에서 실패 처리한다.
    const bool complete = c.lastTx
                              ? time > c.lastTx + MAX_POST_US + 60000
                              : time > captureStart + PRE_US + 10LL * 500000 + MAX_POST_US + 60000;
    auto *data = buffer + side * SAMPLE_CAPACITY;
    if (!complete) {
      if (c.used == SAMPLE_CAPACITY)
        c.error = Error::Overflow;
      else if (!c.used || time > data[c.used - 1].atUs)
        data[c.used++] = {time, captureVertical ? v : h};
      else if (c.error == Error::None) {
        c.error = Error::Timing;
        c.sampleTimeFault = true;
      }
    }
  }
  portEXIT_CRITICAL(&captureMux);
}

void txEvent(MirrorMoveCommand command, int rc, int64_t time) {
  const unsigned side = leftCommand(command) ? 0 : 1;
  portENTER_CRITICAL(&captureMux);
  if (txExpected) {
    auto &c = captures[side];
    const unsigned count = captures[0].sent + captures[1].sent;
    const bool expectedLeft = trialFirstLeft(trial) ^ ((count & 1U) != 0);
    if (command != commands[side] || (side == 0) != expectedLeft)
      c.error = Error::Timing;
    else if (rc != ESP_OK)
      c.error = Error::Can;
    else if (c.sent >= 5)
      c.error = Error::Can;
    else {
      if (c.sent && time <= c.lastTx)
        c.error = Error::Timing;
      c.txUs[c.sent] = time;
      if (!c.sent)
        c.firstTx = time;
      c.lastTx = time;
      ++c.sent;
    }
  }
  portEXIT_CRITICAL(&captureMux);
}

void startCapture(int64_t now) {
  portENTER_CRITICAL(&captureMux);
  captures[0] = Capture{};
  captures[1] = Capture{};
  captureStart = now;
  txExpected = false;
  capturing.store(true, std::memory_order_relaxed);
  portEXIT_CRITICAL(&captureMux);
  phase = Phase::Pre;
  phaseUs = now;
}

void scheduleCapture(int64_t now) {
  mirrorAutoTuneStop();
  stopCapture();
  stopTxRecording();
  boundarySaved = false;
  phase = Phase::Saving;
  phaseUs = now;
}

void beginTrial(int64_t now) {
  portENTER_CRITICAL(&captureMux);
  captures[0] = Capture{};
  captures[1] = Capture{};
  portEXIT_CRITICAL(&captureMux);
  result.status = Status::Running;
  result.trialNumber = trial + 1;
  result.failedMirror = 0;
  passengerTrialActive.store(true, std::memory_order_relaxed);
  captureVertical = trialVertical(trial);
  for (unsigned side = 0; side < 2; ++side) {
    commands[side] = trialCommand(trial, side);
    measurementRetries[side] = 0;
    measurementRetryReason[side] = Error::None;
  }
  passengerRetries = 0;
  scheduleCapture(now);
}

void driveRemaining(int64_t now) {
  const auto left = captureSnapshot(0), right = captureSnapshot(1);
  const unsigned sent = left.sent + right.sent;
  const bool nextLeft = trialFirstLeft(trial) ^ ((sent & 1U) != 0);
  mirrorAutoTuneDrivePair(commands[0], commands[1], 5 - left.sent, 5 - right.sent, nextLeft);
  sendDeadlineUs = now + (12 - static_cast<int64_t>(sent)) * mirrorTuning().slotMs * 1000 + 500000;
  phase = Phase::Sending;
}

void retryPassengerSensor(int64_t now, Error reason = Error::Communication) {
  mirrorAutoTuneStop();
  if (passengerRetries == PASSENGER_SENSOR_RETRIES) {
    finish(reason, now, 2);
    return;
  }
  ++passengerRetries;
  activeRequestedUs = phaseUs = now;
  phase = Phase::WaitActive;
  mirrorSensorsSetMode(MirrorSensorMode::Active);
}

bool outsideRange(uint16_t mv) {
  return mv < 100 || mv > 3100;
}

void beginRangeCheck(const MirrorSensorSnapshot &s, uint8_t axis, uint16_t mv, int64_t now) {
  stopCapture();
  rechecking = true;
  recheckStartedUs = now;
  recheckSequence = axis < 2 ? s.leftSampleCount : s.rightSequence;
  normalReadings = outsideReadings = 0;
  startFailure.recheckAxis = axis + 1;
  startFailure.firstOutMv = mv;
  startFailure.recheckMv = 0;
  startFailure.recheckSamples = 0;
}

void checkNextReading(const MirrorSensorSnapshot &s, int64_t now) {
  const uint8_t axis = startFailure.recheckAxis - 1;
  const uint32_t sequence = axis < 2 ? s.leftSampleCount : s.rightSequence;
  if (sequence == recheckSequence)
    return;
  recheckSequence = sequence;
  const auto mv = channel(s, axis);
  startFailure.recheckMv = mv;
  if (startFailure.recheckSamples < UINT8_MAX)
    ++startFailure.recheckSamples;
  if (outsideRange(mv)) {
    normalReadings = 0;
    if (++outsideReadings >= 2) {
      startFailure.rejectedAxis = axis + 1;
      finish(Error::Bounds, now, axis / 2 + 1);
    }
    return;
  }
  outsideReadings = 0;
  if (++normalReadings < 2)
    return;
  for (uint8_t i = 0; i < 4; ++i)
    if (outsideRange(channel(s, i))) {
      beginRangeCheck(s, i, channel(s, i), now);
      return;
    }
  for (uint8_t i = 0; i < 4; ++i)
    origin[i] = channel(s, i);
  rechecking = false;
  startCapture(now);
}

Error baseline(unsigned side, ContinuousReading &r) {
  const auto c = captureSnapshot(side);
  const auto *data = buffer + side * SAMPLE_CAPACITY;
  ContinuousWindow all, early, late;
  int64_t gap = 0;
  for (size_t i = 0; i < c.used; ++i)
    if (data[i].atUs < captureStart + PRE_US) {
      all.add(data[i].mv);
      if (data[i].atUs < captureStart + PRE_US / 3)
        early.add(data[i].mv);
      if (data[i].atUs >= captureStart + 2 * PRE_US / 3)
        late.add(data[i].mv);
      if (i && data[i].atUs - data[i - 1].atUs > gap)
        gap = data[i].atUs - data[i - 1].atUs;
      if (outsideRange(data[i].mv))
        return Error::Bounds;
    }
  all.summarize();
  early.summarize();
  late.summarize();
  r.available = 1;
  r.preMv = all.mean;
  r.preNoiseMv = r.noiseMv = all.width;
  r.preDriftMv = distance(early.mean, late.mean);
  r.preSamples = all.count;
  r.maxGapMs = (gap + 999) / 1000;
  const bool passenger = side == 1;
  if (gap > (passenger ? AUTO_TUNE_RIGHT_MAX_GAP_US : 100000) ||
      all.count < minimumSamples(PRE_US, passenger) ||
      early.count < minimumSamples(PRE_US / 3, passenger) ||
      late.count < minimumSamples(PRE_US / 3, passenger))
    return Error::DataInsufficient;
  if (all.width > 20)
    return Error::Noise;
  if (r.preDriftMv > all.width / 2 + 2)
    return Error::PreUnstable;
  return Error::None;
}

bool calculateCandidate(StoredState &s) {
  double totalTravel = 0, lead[8]{};
  uint8_t leadCount[8]{};
  uint64_t sumSettleUs = 0;
  s.invalidTuningField = 0;
  for (unsigned segment = 0; segment < SEGMENT_COUNT; ++segment) {
    int64_t previous = 0;
    for (unsigned slot = 0; slot < 10; ++slot) {
      const unsigned side = (trialFirstLeft(segment) ? 0 : 1) ^ (slot & 1U);
      const auto time = s.timing[segment * 2 + side].txUs[slot / 2];
      if (time <= previous) {
        s.invalidTuningField = 8;
        return false;
      }
      previous = time;
    }
    for (unsigned side = 0; side < 2; ++side) {
      const unsigned i = segment * 2 + side;
      const auto &r = s.continuousTrials[i];
      const auto &t = s.timing[i];
      if (!r.available || r.error != Error::None || r.txCount != 5 || !isfinite(t.travelMv) ||
          t.travelMv <= 0 || t.travelMv > 3100 || !isfinite(t.leadMv) || t.leadMv < 0 ||
          t.leadMv > 3100 || t.settleUs > MAX_POST_US) {
        s.invalidTuningField = 8;
        return false;
      }
      const unsigned item = side * 4 + (trialVertical(segment) ? 2 : 0) +
                            (mirrorCommandIncreasesVoltage(trialCommand(segment, side)) ? 0 : 1);
      lead[item] += t.leadMv;
      ++leadCount[item];
      totalTravel += t.travelMv;
      sumSettleUs += t.settleUs;
    }
  }
  if (s.completedSegments != SEGMENT_COUNT || s.completedTrials != RESULT_COUNT) {
    s.invalidTuningField = 8;
    return false;
  }
  auto &v = s.candidate;
  s.pulseMv = static_cast<uint32_t>(lround(totalTravel / 120.0)); // 표시 전용.
  for (unsigned side = 0; side < 2; ++side)
    for (unsigned axis = 0; axis < 2; ++axis) {
      const unsigned item = side * 4 + axis * 2;
      if (leadCount[item] != 3 || leadCount[item + 1] != 3) {
        s.invalidTuningField = 8;
        return false;
      }
      const long inc = lround(lead[item] / 3.0), dec = lround(lead[item + 1] / 3.0);
      if (inc > 1500 || dec > 1500) {
        s.invalidTuningField = 7;
        return false;
      }
      v.leadStop[side][axis] = {static_cast<uint16_t>(inc), static_cast<uint16_t>(dec)};
    }
  // 반올림 전 안정화 시간 24개의 산술평균에 20 ms를 한 번만 더한다.
  v.initialSettleMs = static_cast<uint32_t>((sumSettleUs + 12000) / 24000) + 20;
  v.initialSkipMv = static_cast<uint32_t>(lround(totalTravel * 3.0 / 200.0));
  v.noCorrectionMv = v.overshootMv = v.undershootMv =
      static_cast<uint32_t>(lround(totalTravel / 240.0));
  v.twoFrameMv = static_cast<uint32_t>(lround(totalTravel / 80.0));
  v.learningStepMv = static_cast<uint32_t>(lround(totalTravel / 480.0));
  if (!v.learningStepMv)
    s.invalidTuningField = 1;
  else if (v.noCorrectionMv >= v.twoFrameMv)
    s.invalidTuningField = 2;
  else if (!v.initialSettleMs || v.initialSettleMs > 2000)
    s.invalidTuningField = 3;
  else if (v.initialSkipMv > 3100)
    s.invalidTuningField = 5;
  else if (v.twoFrameMv > 3100)
    s.invalidTuningField = 6;
  else if (mirrorTuningError(v))
    s.invalidTuningField = 4;
  return !s.invalidTuningField;
}

void service(const CanRxSnapshot &c, const MirrorSensorSnapshot &s, int64_t now) {
  if (!bootUs) {
    bootUs = now;
    initialBusEpoch = c.recovery.epoch;
  }
  if (phase == Phase::Reboot) {
    if (now - terminalUs >= 1000000)
      esp_restart();
    return;
  }
  if (phase == Phase::Finishing) {
    if (!mirrorAutoTuneTxPending())
      saveTerminalResult(now);
    return;
  }
  const uint32_t ms = static_cast<uint32_t>(now / 1000);
  const bool freshGear = c.gearValid && ms - c.gearLastMs <= AUTO_TUNE_GEAR_STALE_MS;
  if (!trial) {
    startFailure.gear = c.gearState;
    startFailure.lever = c.mirrorSwitchState;
    startFailure.flags = (freshGear ? 1 : 0) | (c.mirrorSwitchValid ? 2 : 0) |
                         (s.mode == MirrorSensorMode::Active ? 4 : 0) |
                         (s.rightModeCommandAcknowledged ? 8 : 0);
    startFailure.validAxes = (s.leftHorizontalValid ? 1 : 0) | (s.leftVerticalValid ? 2 : 0) |
                             (s.rightHorizontalValid ? 4 : 0) | (s.rightVerticalValid ? 8 : 0);
    for (uint8_t i = 0; i < 4; ++i)
      startFailure.mv[i] = channel(s, i);
    const uint32_t leftAge = ms - s.leftLastMs, rightAge = ms - s.rightLastMs;
    startFailure.leftAgeMs = leftAge > UINT16_MAX ? UINT16_MAX : leftAge;
    startFailure.rightAgeMs = rightAge > UINT16_MAX ? UINT16_MAX : rightAge;
  }
  if (now - bootUs > static_cast<int64_t>(AUTO_TUNE_TOTAL_MS) * 1000) {
    finish(Error::Timeout, now);
    return;
  }
  if (!pConfirmed) {
    if (freshGear && c.gearState != GEAR_STATE_PARK) {
      finish(Error::Park, now);
      return;
    }
    if (!freshGear || !c.mirrorSwitchValid || manual(c.mirrorState)) {
      if (now - bootUs > static_cast<int64_t>(AUTO_TUNE_WAIT_P_MS) * 1000)
        finish(Error::Park, now);
      return;
    }
    pConfirmed = true;
    originalLever = c.mirrorSwitchState;
    lastManualCount = c.mirrorRxCount;
    twai_status_info_t bus{};
    if (twai_get_status_info(&bus) != ESP_OK || bus.state != TWAI_STATE_RUNNING) {
      finish(Error::Can, now);
      return;
    }
    if (c.recovery.offline || c.recovery.epoch != initialBusEpoch) {
      finish(Error::Can, now);
      return;
    }
    initialCanFailures = bus.tx_failed_count;
    buffer = new (std::nothrow) Sample[2 * SAMPLE_CAPACITY];
    if (!buffer) {
      finish(Error::Memory, now);
      return;
    }
    result.candidate = mirrorTuning();
    activeRequestedUs = now;
    mirrorSensorsSetMode(MirrorSensorMode::Active);
    phase = Phase::WaitActive;
    phaseUs = now;
  }
  // 기존 정책에 따라 시작 시 P를 확인하고 이후 P 이외의 기어를 새로 수신하면 취소한다.
  // 최초 확인 후 기어 프레임 수신에 공백이 생기는 것은 허용한다.
  if (c.gearValid && c.gearState != GEAR_STATE_PARK) {
    finish(Error::Park, now);
    return;
  }
  twai_status_info_t bus{};
  if (twai_get_status_info(&bus) != ESP_OK || bus.state != TWAI_STATE_RUNNING ||
      c.recovery.offline || c.recovery.epoch != initialBusEpoch ||
      bus.tx_failed_count != initialCanFailures) {
    finish(Error::Can, now);
    return;
  }
  if (!c.mirrorSwitchValid || c.mirrorSwitchState != originalLever ||
      (c.mirrorRxCount != lastManualCount && manual(c.mirrorState))) {
    finish(Error::User, now);
    return;
  }
  lastManualCount = c.mirrorRxCount;
  if (now - lastTempUs >= 1000000) {
    lastTempUs = now;
    const float temp = temperatureRead();
    if (!isfinite(temp) || temp >= AUTO_TUNE_MAX_TEMP_C) {
      finish(Error::Temperature, now);
      return;
    }
  }
  if (phase == Phase::Committing) {
    if (mirrorAutoTuneTxPending())
      return;
    if (!commitCandidate(result)) {
      finish(Error::Storage, now);
      return;
    }
    finish(Error::None, esp_timer_get_time());
    return;
  }
  if (phase == Phase::WaitActive && mirrorAutoTuneTxPending())
    return;
  const auto left = captureSnapshot(0), right = captureSnapshot(1);
  const Capture snapshot[2] = {left, right};
  for (unsigned side = 0; side < 2; ++side) {
    const auto e = snapshot[side].error;
    if (e == Error::Can || e == Error::Overflow) {
      finish(e, now, side + 1);
      return;
    }
  }
  const int64_t l = s.leftActiveSampleUs, r = s.rightActiveSampleUs;
  const bool leftReady = s.leftHorizontalValid && s.leftVerticalValid && l > activeRequestedUs &&
                         now - l <= AUTO_TUNE_SENSOR_STALE_US;
  const bool rightReady = s.rightModeCommandAcknowledged &&
                          s.rightCommandAckPeriodMs == MIRROR_SENSOR_ACTIVE_PERIOD_MS &&
                          s.rightHorizontalValid && s.rightVerticalValid && r > activeRequestedUs &&
                          now - r <= AUTO_TUNE_RIGHT_MAX_AGE_US;
  if (phase == Phase::Saving) {
    if (mirrorAutoTuneTxPending())
      return;
    if (!boundarySaved) {
      if (!writeState(result)) {
        finish(Error::Storage, now);
        return;
      }
      if (!startDiagnosticSaved && startFailure.recheckAxis && startFailure.confirmedFrames) {
        writeStartFailure(startFailure);
        startDiagnosticSaved = true;
      }
      phaseUs = esp_timer_get_time();
      boundarySaved = true;
      return;
    }
    if (now - phaseUs >= static_cast<int64_t>(SENSOR_PREPARATION_TIMEOUT_MS) * 1000) {
      finish(Error::Communication, now);
      return;
    }
    if (s.mode == MirrorSensorMode::Active && leftReady && rightReady && l > phaseUs &&
        r > phaseUs) {
      startCapture(esp_timer_get_time());
      if (!trial && !startFailure.requestedFrames)
        for (uint8_t i = 0; i < 4; ++i)
          if (outsideRange(origin[i]) || outsideRange(channel(s, i))) {
            beginRangeCheck(s, i, outsideRange(channel(s, i)) ? channel(s, i) : origin[i], now);
            break;
          }
    }
    return;
  }
  if (rechecking) {
    if (now - recheckStartedUs >= static_cast<int64_t>(SENSOR_PREPARATION_TIMEOUT_MS) * 1000) {
      finish(startFailure.recheckSamples ? Error::PreUnstable : Error::Communication, now,
             (startFailure.recheckAxis - 1) / 2 + 1);
      return;
    }
    if (s.mode == MirrorSensorMode::Active && leftReady && rightReady)
      checkNextReading(s, now);
    return;
  }
  if (phase == Phase::WaitActive) {
    if (s.rightModeCommandFailed ||
        now - phaseUs > static_cast<int64_t>(SENSOR_PREPARATION_TIMEOUT_MS) * 1000) {
      if (s.rightModeCommandFailed || !rightReady)
        retryPassengerSensor(now);
      else
        finish(Error::Communication, now, 1);
      return;
    }
    if (s.mode != MirrorSensorMode::Active || !leftReady || !rightReady)
      return;
    if (!originReady) {
      if (!firstTrialReadyAfterUs) {
        firstTrialReadyAfterUs = now + FIRST_TRIAL_SETTLE_US;
        phaseUs = now;
      }
      if (l <= firstTrialReadyAfterUs || r <= firstTrialReadyAfterUs)
        return;
      for (uint8_t i = 0; i < 4; ++i)
        origin[i] = channel(s, i);
      originReady = true;
      beginTrial(now);
      return;
    }
    if (!left.sent && !right.sent && left.error == Error::None && right.error == Error::Timing &&
        right.sampleTimeFault && !txExpected) {
      scheduleCapture(now);
      return;
    }
    for (unsigned side = 0; side < 2; ++side)
      if (snapshot[side].error != Error::None) {
        finish(snapshot[side].error, now, side + 1);
        return;
      }
    if (!left.sent && !right.sent) {
      scheduleCapture(now);
      return;
    }
    if (left.sent < 5 || right.sent < 5)
      driveRemaining(now);
    else {
      stopTxRecording();
      phase = Phase::Post;
    }
    return;
  }
  if (s.mode != MirrorSensorMode::Active || !leftReady) {
    finish(Error::Communication, now, 1);
    return;
  }
  if (!rightReady) {
    retryPassengerSensor(now);
    return;
  }
  for (uint8_t i = 0; i < 4; ++i) {
    const int value = channel(s, i);
    if (outsideRange(value) ||
        (excursion[i] && abs(value - static_cast<int>(origin[i])) > excursion[i])) {
      if (!trial && phase == Phase::Pre && !startFailure.requestedFrames) {
        beginRangeCheck(s, i, value, now);
        return;
      }
      if (!trial)
        startFailure.rejectedAxis = i + 1;
      finish(Error::Bounds, now, i / 2 + 1);
      return;
    }
  }
  for (unsigned side = 0; side < 2; ++side)
    if (snapshot[side].error != Error::None) {
      if (side == 1 && !left.sent && !right.sent)
        retryPassengerSensor(now, snapshot[side].error);
      else
        finish(snapshot[side].error, now, side + 1);
      return;
    }
  if (phase == Phase::Pre && now - phaseUs >= PRE_US + AUTO_TUNE_RIGHT_MAX_AGE_US) {
    stopCapture();
    bool retry = false;
    for (unsigned side = 0; side < 2; ++side) {
      auto &reading = result.continuousTrials[trial * 2 + side];
      const auto e = baseline(side, reading);
      reading.error = e;
      reading.retryCount = measurementRetries[side];
      reading.retryReason = measurementRetryReason[side];
      if (e != Error::None) {
        if (e == Error::Bounds && !trial && !startFailure.requestedFrames) {
          const unsigned axis = side * 2 + (captureVertical ? 1 : 0);
          beginRangeCheck(s, axis, channel(s, axis), now);
          return;
        }
        if (measurementRetries[side] >= 2) {
          finish(e, now, side + 1);
          return;
        }
        ++measurementRetries[side];
        measurementRetryReason[side] = e;
        retry = true;
      }
    }
    if (retry) {
      scheduleCapture(now);
      return;
    }
    for (unsigned side = 0; side < 2; ++side)
      result.continuousTrials[trial * 2 + side] = ContinuousReading{};
    portENTER_CRITICAL(&captureMux);
    capturing.store(true, std::memory_order_relaxed);
    txExpected = true;
    portEXIT_CRITICAL(&captureMux);
    if (!trial)
      startFailure.requestedFrames = 10;
    driveRemaining(now);
    return;
  }
  if (phase == Phase::Sending) {
    if (left.sent == 5 && right.sent == 5) {
      mirrorAutoTuneStop();
      if (mirrorAutoTuneTxPending())
        return;
      stopTxRecording();
      phase = Phase::Post;
    } else if (now > sendDeadlineUs) {
      finish(Error::Timeout, now);
      return;
    }
  }
  if (phase != Phase::Post)
    return;
  for (unsigned side = 0; side < 2; ++side) {
    const auto cside = captureSnapshot(side);
    if (cside.done || now - cside.lastTx < cside.postUs + (side ? AUTO_TUNE_RIGHT_MAX_AGE_US : 0))
      continue;
    size_t n = cside.used;
    const auto *data = buffer + side * SAMPLE_CAPACITY;
    while (n && data[n - 1].atUs > cside.lastTx + cside.postUs + 60000)
      --n;
    Measurement measured{};
    const auto e =
        analyze(data, n, captureStart, cside.firstTx, cside.lastTx,
                mirrorCommandIncreasesVoltage(commands[side]), mirrorTuning().slotMs * 2000, true,
                measured, PRE_US, cside.postUs, false, cside.txUs, side == 1);
    auto &reading = result.continuousTrials[trial * 2 + side];
    reading = measured.diagnostic;
    reading.txCount = cside.sent;
    reading.retryCount = measurementRetries[side];
    reading.retryReason = measurementRetryReason[side];
    recordTiming(side, cside);
    if (n)
      result.timing[trial * 2 + side].lastSampleUs = data[n - 1].atUs;
    if (e != Error::None) {
      if ((e == Error::FinalUnstable || e == Error::Unstable || e == Error::DataInsufficient) &&
          measurementRetries[side] < 2) {
        ++measurementRetries[side];
        measurementRetryReason[side] = e;
        captures[side].postUs += 500000;
        continue;
      }
      finish(e, now, side + 1);
      return;
    }
    auto &timing = result.timing[trial * 2 + side];
    timing.travelMv = measured.travelMvExact;
    timing.leadMv = measured.leadMvExact;
    timing.settleUs = measured.settleUs;
    const auto settleMs = (measured.settleUs + 500) / 1000;
    if (settleMs > result.maxSettleMs)
      result.maxSettleMs = settleMs;
    if (measured.noiseMv > result.maxNoiseMv)
      result.maxNoiseMv = measured.noiseMv;
    const unsigned axis = side * 2 + (captureVertical ? 1 : 0);
    if (!excursion[axis])
      excursion[axis] = static_cast<uint16_t>(ceil(measured.travelMvExact * 2) + 20);
    portENTER_CRITICAL(&captureMux);
    captures[side].done = true;
    portEXIT_CRITICAL(&captureMux);
    ++result.completedTrials;
  }
  if (!captureSnapshot(0).done || !captureSnapshot(1).done)
    return;
  if (!trial && startFailure.recheckAxis) {
    startFailure.stage = StartStage::Sending;
    startFailure.confirmedFrames = 10;
    startFailure.elapsedMs = (now - bootUs) / 1000;
  }
  ++result.completedSegments;
  stopCapture();
  ++trial;
  if (trial < SEGMENT_COUNT) {
    beginTrial(now);
    return;
  }
  passengerTrialActive.store(false, std::memory_order_relaxed);
  result.trialNumber = 0;
  if (!calculateCandidate(result)) {
    finish(Error::InvalidTuning, now);
    return;
  }
  mirrorAutoTuneStop();
  stopTxRecording();
  phase = Phase::Committing;
}
}
}

namespace {
bool g_autoTuneServiceAp = false;
}

bool autoTunePassengerTrialActive() {
  return auto_tune::passengerTrialActive.load(std::memory_order_relaxed);
}

bool autoTuneNeedsServiceAp() {
  return g_autoTuneServiceAp;
}

bool autoTuneBootBegin(bool allowRun) {
  bool run = false;
  const bool ok = auto_tune::consumeArm(allowRun, run, g_autoTuneServiceAp);
  if (!ok) {
    auto_tune::StartFailure failure{};
    failure.stage = auto_tune::StartStage::Reservation;
    failure.error = auto_tune::Error::Storage;
    auto_tune::writeStartFailure(failure);
  }
  if (run) {
    MirrorTuning stored{};
    uint32_t generation = 0;
    if (!mirrorTuningReadStoredWithGeneration(stored, generation)) {
      auto_tune::StartFailure failure{};
      failure.stage = auto_tune::StartStage::Tuning;
      failure.error = auto_tune::Error::Storage;
      auto_tune::writeStartFailure(failure);
      auto &failed = auto_tune::stateScratch;
      failed = auto_tune::StoredState{};
      failed.status = auto_tune::Status::Failed;
      failed.error = auto_tune::Error::Storage;
      auto_tune::writeState(failed);
      g_autoTuneServiceAp = true;
      return false;
    }
    autoTuneSampleSink() = auto_tune::sampleEvent;
    autoTuneTxSink() = auto_tune::txEvent;
    autoTuneControlService() = auto_tune::service;
  }
  return ok;
}
