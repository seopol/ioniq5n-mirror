#pragma once

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/twai.h>

#include "../mirror_config.h"

// ============================================================================
// TWAI 하드웨어 핀
// ============================================================================
// 기존 오토미러 TWAI 배선 기준. 새 PCB 핀 배치가 바뀌면 이 두 값만 수정한다.
// ESP32-S3에는 CAN 컨트롤러(TWAI)는 있지만 CANH/CANL 트랜시버는 없으므로,
// 이 GPIO와 외부 CAN 트랜시버의 TXD/RXD를 연결해야 한다.
// 실제 핀 값은 mirror_config.h의 CAN_TX_PIN/CAN_RX_PIN에서 수정한다.

// ============================================================================
// 이 프로젝트에서 사용하는 수신 CAN ID
// ============================================================================
// STD: 11비트 표준 ID, EXT: 29비트 확장 ID
// 실제 ID 값은 mirror_config.h에서 수정한다.

// ============================================================================
// 다른 태스크에서 안전하게 읽을 CAN 수신 상태 묶음
// ============================================================================
// mirrorValid/gearValid가 false이면 부팅 후 해당 프레임을 아직 한 번도
// 정상적으로 받지 못했다는 뜻이다. 상태값을 사용하기 전에 반드시 확인한다.
// Alert task publishes a monotonically increasing epoch even for a short outage.
struct CanRecovery {
  uint32_t epoch, startedMs, finishedEpoch, finishedMs, txFailures;
  int32_t result;
  uint16_t txErrors, rxErrors;
  bool offline;
};

struct CanRxSnapshot {
  bool mirrorValid;
  bool mirrorSwitchValid;
  bool gearValid;

  uint8_t mirrorState;       // STD 0x401 data[3]
  uint8_t mirrorSwitchState; // 0x01/0x02/0x03 레버 위치만 별도 저장
  uint8_t gearState;         // EXT 0x00C03504 data[0]

  // 마지막 정상 수신 시각과 누적 횟수. 향후 통신 끊김과 값 갱신 여부를
  // 판정할 때 사용할 수 있다.
  uint32_t mirrorLastMs;
  uint32_t mirrorSwitchLastMs;
  uint32_t gearLastMs;
  uint32_t mirrorRxCount;
  uint32_t mirrorSwitchRxCount;
  uint32_t gearRxCount;
  CanRecovery recovery;
};

// ============================================================================
// 외부에서 사용하는 CAN API
// ============================================================================

// setup() 첫머리에서 호출한다. TX를 HIGH로 HOLD하고, 모든 esp_restart()/
// ESP.restart()에 적용되는 종료 핸들러를 등록한다. HOLD는 CAN 준비 후 해제한다.
bool canBusPrepareTxPin();

// 등록된 종료 핸들러. 새 송신/복구를 차단하고 TX를 HIGH로 HOLD한다.
// 수신 대기 중인 태스크와 드라이버 큐는 삭제하지 않는다. 중복 호출은 무해하다.
void canBusPrepareForRestart();

// 500kbps TWAI 시작 및 백그라운드 태스크 생성. 성공하면 true를 반환한다.
bool canBusBegin();

// 수신 태스크가 갱신하는 전체 상태를 크리티컬 섹션 안에서 한 번에 복사한다.
// 반환된 구조체는 지역 복사본이므로 호출한 태스크에서 자유롭게 사용할 수 있다.
CanRxSnapshot canBusGetSnapshot();
bool canBusReadyForRetry();

// 미러 제어 송신부의 공통 TWAI API. 재부팅 중이거나 TWAI가 RUNNING 상태가
// 아니면 ESP_ERR_INVALID_STATE를 반환한다.
esp_err_t canBusTransmit(const twai_message_t &message, TickType_t waitTicks = 0);
