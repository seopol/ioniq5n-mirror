#pragma once

#include <Arduino.h>

// ============================================================================
// 현재 선택/고정된 사용자 프로필의 목표 전압값
// ============================================================================
// 모든 값은 센서 저장값과 같은 mV 정수 형식이다.
// 예: 0.40V=400, 1.50V=1500, 3.00V=3000
struct MirrorTargetProfile {
  // normal과 reverse 위치가 모두 학습되어 있으면 true로 자동 반영된다.
  bool configured;

  uint16_t leftDownVerticalMv;    // 운전석 하향 목표값
  uint16_t leftDownHorizontalMv;  // 운전석 하향 횡방향 목표값
  uint16_t rightDownVerticalMv;   // 조수석 하향 목표값
  uint16_t rightDownHorizontalMv; // 조수석 하향 횡방향 목표값

  uint16_t leftUpVerticalMv;    // 운전석 복원 상향 목표값
  uint16_t leftUpHorizontalMv;  // 운전석 복원 횡방향 목표값
  uint16_t rightUpVerticalMv;   // 조수석 복원 상향 목표값
  uint16_t rightUpHorizontalMv; // 조수석 복원 횡방향 목표값
};

// 현재 P1/P2의 NVS에서 읽거나 자동 학습한 normal/reverse 값을 기존 필드 이름으로도 볼 수
// 있게 유지하는 호환용 전역변수다. 런타임 제어의 실제 원본은 NVS 메모리이며,
// 이 구조체를 직접 수정해도 NVS 목표가 변경되지는 않는다.
extern MirrorTargetProfile g_mirrorTargetProfile;

enum class MirrorRequestedPose : uint8_t {
  None = 0,
  Down,
  Up,
};

enum class MirrorControlStage : uint8_t {
  Idle = 0,
  VerticalMove,
  VerticalSettle,
  HorizontalMove,
  HorizontalSettle,
  Complete,
  Fault,
};

// 디버깅 및 추후 AP 설정 화면에서 확인할 수 있는 제어 상태다.
struct MirrorControlSnapshot {
  bool automationEnabled;
  bool timerRunning;
  MirrorRequestedPose requestedPose;
  MirrorControlStage stage;
  bool leftFrameEnabled;
  bool rightFrameEnabled;
  uint32_t sentFrameCount;
  uint32_t skippedSlotCount;
  uint32_t droppedFrameCount;
};

// 하드웨어 타이머, 고우선순위 CAN 송신 태스크, 위치제어 태스크를 시작한다.
bool mirrorControlBegin();

MirrorControlSnapshot mirrorControlGetSnapshot();
