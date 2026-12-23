#pragma once

#include <Arduino.h>

// ============================================================================
// 운전석·조수석 위치센서 네 값을 하나로 묶은 NVS 저장 단위
// ============================================================================
// 모든 값은 센서 모듈과 동일한 mV 정수 형식이다.
struct MirrorPositionSet {
  uint16_t leftHorizontalMv;
  uint16_t leftVerticalMv;
  uint16_t rightHorizontalMv;
  uint16_t rightVerticalMv;
};

static_assert(sizeof(MirrorPositionSet) == 8,
              "MirrorPositionSet NVS format must remain 8 bytes");

// 프로필마다 한 개씩 NVS에서 읽어 RAM에 유지하는 미러 위치 메모리다.
struct MirrorPositionMemory {
  MirrorPositionSet normal{};   // 일반주행 위치
  MirrorPositionSet reverse{};  // 후진 하향 위치

  bool normalValid = false;
  bool reverseValid = false;
};

enum class MirrorProfileId : uint8_t {
  Profile1 = 0,
  Profile2,
  None,
};

constexpr uint8_t MIRROR_PROFILE_COUNT = 2;

// P1은 기존 mirrorPos, P2는 mirrorPos2의 normal/reverse를 읽는다.
// 키가 아직 없으면 해당 위치의 valid 값은 false로 유지한다.
bool mirrorPositionStorageLoad(MirrorProfileId profile,
                               MirrorPositionMemory &memory);

// 일반주행 위치 네 값을 하나의 NVS blob으로 저장한다.
bool mirrorPositionStorageSaveNormal(MirrorProfileId profile,
                                     const MirrorPositionSet &position);

// 후진 위치 네 값을 하나의 NVS blob으로 저장한다.
bool mirrorPositionStorageSaveReverse(MirrorProfileId profile,
                                      const MirrorPositionSet &position);

// AP에서 P1/P2의 복귀·후진 네 축 목표를 모두 1200mV로 저장하고 다시 읽어 확인한다.
// 실행 중 제어기의 RAM 목표는 바꾸지 않으므로 재부팅 후 적용한다.
// false이면 일부 목표만 변경됐을 수 있으므로 다시 초기화해야 한다.
bool mirrorPositionStorageResetAll();

