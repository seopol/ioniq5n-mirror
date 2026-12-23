#pragma once
#include "../storage/mirror_tuning.h"
#include <stdint.h>

// 일회성 부팅 진입 및 AP 상태.
bool autoTuneBootBegin(bool allowRun);
bool autoTuneNeedsServiceAp();

// AP에서 조회하는 저장 상태이다. 이전 단일 프레임 진단 기록도 읽을 수 있다.
namespace auto_tune {
enum class Error : uint32_t {
  None,
  Interrupted,
  Park,
  User,
  Communication,
  Can,
  Memory,
  Overflow,
  Timing,
  Noise,
  NoMotion,
  WrongDirection,
  Unstable,
  Bounds,
  Timeout,
  Temperature,
  Storage,
  Uncertain,
  PreUnstable,
  FinalUnstable,
  DataInsufficient,
  RepeatInconsistent,
  InvalidTuning,
  LimitSuspected
};
enum class Status : uint32_t {
  None,
  Reserved,
  Running,
  Committing,
  Success,
  Cancelled,
  Failed,
  Interrupted
};
enum class StartStage : uint8_t { None, Reservation, Tuning, Park, Active, Baseline, Sending };

struct StartFailure {
  Error error = Error::None;
  uint32_t elapsedMs = 0;
  uint16_t mv[4]{};
  uint16_t leftAgeMs = 0, rightAgeMs = 0, samples = 0;
  StartStage stage = StartStage::None;
  uint8_t gear = 0, lever = 0, flags = 0, validAxes = 0, rejectedAxis = 0, retries = 0;
  // 패딩을 포함한 기존 startFail 레코드 전체 뒤에 추가한다.
  alignas(4) uint16_t firstOutMv = 0;
  uint16_t recheckMv = 0;
  uint8_t recheckAxis = 0, recheckSamples = 0, requestedFrames = 0, confirmedFrames = 0;
};

// flags의 비트 0..3은 각각 최신 기어, 유효 레버, ACTIVE, 보조석 ACTIVE ACK를 나타낸다.
// validAxes는 mv와 같은 순서이다. rejectedAxis는 1부터 시작하며 해당 없으면 0이다.
bool readStartFailure(StartFailure &failure);

struct PulseReading {
  uint32_t available = 0;
  int16_t travelMv = 0;
  uint16_t preMv = 0, finalMv = 0, noiseMv = 0;
  Error error = Error::None;
  uint64_t txAtUs = 0, preEndUs = 0;
  uint16_t preSamples = 0, finalSamples = 0, preNoiseMv = 0, finalNoiseMv = 0;
  uint32_t preStdMilliMv = 0, finalStdMilliMv = 0, confidenceMilliMv = 0;
  int32_t travelMilliMv = 0;
  uint32_t preMeanMilliMv = 0, finalMeanMilliMv = 0;
  uint32_t preDriftMilliMv = 0, finalDriftMilliMv = 0;
  uint32_t repeatThresholdMilliMv = 0, txCount = 0, diagnosticsValid = 0;
};

struct PulseTrial {
  PulseReading preparation{}, measurement{};
};

struct ContinuousReading {
  uint16_t leadMv = 0, noiseMv = 0;
  uint32_t settleMs = 0, available = 0;
  Error error = Error::None;
  uint16_t preMv = 0, finalMv = 0, preNoiseMv = 0, finalNoiseMv = 0;
  int16_t travelMv = 0, lastIntervalMv = 0;
  uint16_t txMv = 0, maxReverseMv = 0, preDriftMv = 0, finalDriftMv = 0;
  uint16_t maxGapMs = 0, missingPermille = 0, preSamples = 0, finalSamples = 0;
  uint16_t motionThresholdMv = 0, settleBandMv = 0, retryCount = 0, txCount = 0;
  uint32_t observationMs = 0;
  Error retryReason = Error::None;
};

constexpr uint32_t SEGMENT_COUNT = 12, RESULT_COUNT = 24, FRAMES_PER_MIRROR = 5;
enum class ResultFormat : uint32_t { Sequential = 0, Alternating = 1 };

struct TrialTiming {
  int64_t txUs[FRAMES_PER_MIRROR]{};
  int64_t firstSampleUs = 0, lastSampleUs = 0;
  double travelMv = 0, leadMv = 0; // 최종 설정값 계산에 사용하는 반올림 전 입력값.
  uint32_t settleUs = 0, radioRetries = 0;
};

static_assert(sizeof(double) == 8 && sizeof(TrialTiming) == 80, "Trial timing storage layout");

struct StoredState {
  uint32_t version = 7, armed = 0;
  Status status = Status::None;
  Error error = Error::None;
  uint32_t completedTrials = 0, pulseMv = 0, maxSettleMs = 0, maxNoiseMv = 0, baseGeneration = 0;
  MirrorTuning candidate{};
  uint32_t trialNumber = 0; // Alternating에서는 1부터 시작하는 구간 번호이며 이전 형식에서는 시험 번호이다.
  uint32_t pulsePhase = 0;  // 0=연속 시험, 1=준비, 2=측정.
  PulseTrial pulseTrials[4]{};
  ContinuousReading continuousTrials[RESULT_COUNT]{}; // [segment*2 + side].
  uint32_t invalidTuningField = 0;
  ResultFormat format = ResultFormat::Alternating;
  uint32_t completedSegments = 0, failedMirror = 0; // 0=공통, 1=운전석, 2=보조석.
  TrialTiming timing[RESULT_COUNT]{};
  uint32_t reserved = 0; // 8바이트 정렬을 고려해 체크섬을 마지막에 유지한다.
  uint32_t checksum = 0;
};

bool trialVertical(uint32_t segment);
bool trialPositive(uint32_t segment);
bool trialFirstLeft(uint32_t segment);
uint32_t trialRepeat(uint32_t segment);
bool readState(StoredState &state);
bool setArmed(bool enabled);
}
