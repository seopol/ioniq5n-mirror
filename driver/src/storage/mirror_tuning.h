#pragma once

#include "../mirror_config.h"

// 제어 태스크 시작 전에 읽는다. AP에서는 다음 부팅에 사용할 기록만 저장한다.
struct MirrorTuningLegacy {
  uint32_t slotMs, initialSettleMs, correctionSettleMs;
  uint32_t noCorrectionMv, twoFrameMv;
  uint32_t overshootMv, undershootMv, learningStreak, learningStepMv;
  LeadStopOffset leadStop[2][2];
};

struct MirrorTuning {
  uint32_t slotMs, initialSettleMs, correctionSettleMs;
  uint32_t noCorrectionMv, twoFrameMv;
  uint32_t overshootMv, undershootMv, learningStreak, learningStepMv;
  LeadStopOffset leadStop[2][2];
  uint32_t initialSkipMv; // 최초 추종 전에 허용하는 원래 목표와의 오차.
};

MirrorTuning mirrorTuningDefaults();
const MirrorTuning &mirrorTuning();
bool mirrorTuningBegin();       // 저장값이 유효하지 않거나 읽을 수 없으면 컴파일 시 기본값을 유지한다.
bool mirrorTuningLoadedValid(); // false이면 이번 부팅에서 학습도 비활성화한다.
bool mirrorTuningReadStored(MirrorTuning &value);
const char *mirrorTuningError(const MirrorTuning &value); // nullptr이면 유효하다.
bool mirrorTuningSave(const MirrorTuning &value);         // 버전 정보가 있는 단일 NVS 블롭.
bool mirrorTuningReadStoredWithGeneration(MirrorTuning &value, uint32_t &generation);
bool mirrorTuningSaveAuto(const MirrorTuning &value); // 이전 학습 기록을 원자적으로 사용 대상에서 제외한다.
uint32_t mirrorTuningLearningGeneration();
bool mirrorTuningRestoreDefaults(); // 학습 기록과 미러 위치는 변경하지 않는다.
bool mirrorTuningParseUnsigned(const char *text, uint32_t &value);
