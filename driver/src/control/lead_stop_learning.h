#pragma once

#include <Arduino.h>

// [왼쪽/오른쪽][수평/수직][전압 증가/감소], P1/P2 공유.
constexpr uint8_t LEAD_STOP_LEARNING_ITEM_COUNT = 8;

// [운전석 수평 증가/감소, 운전석 수직 증가/감소,
//  보조석 수평 증가/감소, 보조석 수직 증가/감소].
// 학습이 OFF여도 저장값을 조회할 수 있다. 유효하지 않은 항목은 0과 구분한다.
struct LeadStopLearningStoredSnapshot {
  int32_t adjustmentMv[LEAD_STOP_LEARNING_ITEM_COUNT]{};
  bool valid[LEAD_STOP_LEARNING_ITEM_COUNT]{};
};

// AP 조회 전용이다. 기록이 없으면 0으로 표시하고 읽기 오류나 데이터 손상 시 false를 반환한다.
// 현재 학습 설정, 기록, 연속 횟수, NVS 내용은 변경하지 않는다.
bool leadStopLearningReadStoredSnapshot(LeadStopLearningStoredSnapshot &snapshot);

struct LeadStopLearningBatch {
  bool valid = true;
  uint8_t observedMask = 0;
  uint32_t initialDroppedFrames = 0; // 제어기가 이동 중 송신 오류 여부를 판별할 기준
  int8_t outcomes[LEAD_STOP_LEARNING_ITEM_COUNT]{};
};

// 부팅 때 한 번 설정을 읽는다. OFF이면 학습 레코드에는 접근하지 않는다.
// 읽기 오류 시 학습만 비활성화하고 기본 미러 제어는 계속할 수 있다.
bool leadStopLearningBegin();
bool leadStopLearningIsEnabled();

// AP 설정 저장은 현재 실행 상태를 바꾸지 않는다. 재부팅 후 적용한다.
bool leadStopLearningReadEnabledSetting(bool &enabled);
bool leadStopLearningSaveEnabledSetting(bool enabled);
// AP 전용으로 학습 보정값과 연속 횟수만 지우고 학습 설정과 위치는 유지한다.
// 재부팅 전까지 실행 중인 RAM 기록은 유지한다.
bool leadStopLearningResetStored();

// 부호 있는 학습 가감값. OFF이면 항상 0, NVS 접근 없음.
int32_t leadStopLearningAdjustment(bool left, bool vertical, bool increasing);

// 단발 보정 전 안정화 샘플만 임시 기록한다. 플래시 쓰기는 하지 않는다.
void leadStopLearningObserve(LeadStopLearningBatch &batch, bool left, bool vertical,
                             bool increasing, uint16_t currentMv, uint16_t targetMv);

// 전체 이동 정상 완료/송신 정지 후 호출. 변화한 항목만 개별 원자적 blob으로 저장.
// 실패한 항목의 RAM 상태는 이전 값을 유지한다. 동일 batch는 재사용하지 않는다.
bool leadStopLearningCommit(LeadStopLearningBatch &batch);
