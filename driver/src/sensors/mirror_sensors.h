#pragma once

#include <Arduino.h>

#include "../mirror_config.h"
#include "../communication/mirror_sensor_protocol.h"

// ============================================================================
// 운전석(왼쪽) 미러 위치센서 ADC 핀
// ============================================================================
// ESP-NOW/Wi-Fi 사용 중에도 안정적으로 읽을 수 있도록 ADC1 핀을 사용한다.
// 새 PCB 핀 배치가 정해지면 mirror_config.h의 센서 핀 값을 변경한다.

// ============================================================================
// 조수석 센서 보드의 ESP-NOW MAC 주소 예시
// ============================================================================
// 반드시 실제 조수석 ESP32의 Wi-Fi STA MAC 주소로 교체해야 한다.
// 예시 표기: 02:00:00:00:02:01
// 실제 MAC과 채널은 mirror_config.h에서 수정한다.

// 두 ESP32가 반드시 같은 Wi-Fi 채널을 사용해야 ESP-NOW 통신이 가능하다.
// 향후 OTA AP 모드도 가능하면 같은 채널로 설정한다.

enum class MirrorSensorMode : uint8_t {
  Idle = 0, // 복귀 완료 후: 설정된 Idle 주기로 낮춤
  Active,   // R 감지부터 복귀 완료까지: 설정된 Active 주기로 갱신
};

enum class PassengerApRequestStatus : uint8_t {
  Idle = 0,
  Pending,
  Acknowledged,
  Failed,
};

// ============================================================================
// 네 개 위치센서의 최신 상태
// ============================================================================
// 변수명 대응:
//   leftHorizontalPositionSensorMv  = 왼쪽좌우위치센서
//   leftVerticalPositionSensorMv    = 왼쪽상하위치센서
//   rightHorizontalPositionSensorMv = 오른쪽좌우위치센서
//   rightVerticalPositionSensorMv   = 오른쪽상하위치센서
struct MirrorSensorSnapshot {
  MirrorSensorMode mode;
  uint16_t localUpdatePeriodMs;
  uint16_t rightRequestedTransmitPeriodMs;

  uint16_t leftHorizontalPositionSensorMv;
  uint16_t leftVerticalPositionSensorMv;
  uint16_t rightHorizontalPositionSensorMv;
  uint16_t rightVerticalPositionSensorMv;

  bool leftHorizontalValid;
  bool leftVerticalValid;
  bool rightHorizontalValid;
  bool rightVerticalValid;

  uint32_t leftLastMs;
  uint32_t rightLastMs;
  uint32_t rightLastCommunicationMs;
  uint32_t leftMeasurementDurationUs;
  uint32_t leftMeasurementOverrunCount;
  uint32_t leftSampleCount;
  uint32_t rightPacketCount;
  uint32_t rightSequence;
  uint32_t rejectedEspNowPacketCount;
  uint32_t rightCommandSequence;
  uint32_t rightCommandAckSequence;
  uint32_t rightCommandAckCount;
  uint32_t rightCommandAttemptCount;
  uint32_t rightCommandSendFailureCount;
  uint32_t espNowReinitializationCount;
  uint16_t rightCommandAckPeriodMs;
  bool rightModeCommandAcknowledged;
  bool rightModeCommandFailed;
  // 전압 및 시퀀스와 함께 기록한다. 0은 ACTIVE 측정값이 없음을 뜻한다.
  int64_t leftActiveSampleUs;
  int64_t rightActiveSampleUs;
};

// ADC, ESP-NOW 수신 콜백, 로컬 센서 측정 태스크를 초기화한다.
bool mirrorSensorsBegin();

// Active/Idle 센서 주기를 변경한다. Active 전환 시 기존 센서 valid를 내리고
// 새 20ms 샘플을 기다리며, 로컬 센서 태스크를 즉시 깨운다. 동시에 조수석에는
// 같은 송신주기를 적용하라는 ESP-NOW 명령을 보낸다.
// 반환값은 RF 태스크가 요청을 접수했는지를 뜻한다. 원격 적용 확인은
// CommitAck 뒤에만 올라가며 기존 제어기는 그 후의 새 샘플까지 기다린다.
bool mirrorSensorsSetMode(MirrorSensorMode mode);

// 기존 제어 API 유지. 통신 처리는 RF 태스크로 통합되어 이 함수는 대기/폴링하지 않는다.
void mirrorSensorsService();

// 조수석 AP 전환도 같은 SYNC/Commit 트랜잭션을 사용한다.
bool mirrorSensorsRequestPassengerApMode();
PassengerApRequestStatus mirrorSensorsGetPassengerApRequestStatus();
void mirrorSensorsClearPassengerApRequestStatus();

// 운전석 AP 모드에서는 의도적인 조수석 무수신으로 재초기화/재부팅하지 않게 한다.
void mirrorSensorsSetCommunicationRecoveryEnabled(bool enabled);

// RF 태스크만 호출하는 통합 통신 백엔드.
void mirrorSensorsRadioAttempt(MirrorSensorCommand command, uint32_t sequence, esp_err_t result);
void mirrorSensorsRadioFailed(MirrorSensorCommand command, uint32_t sequence);
bool mirrorSensorsRadioReinitialize();
void mirrorSensorsRadioApplied(MirrorSensorCommand command, uint32_t requestId, uint16_t period);
void mirrorSensorsRadioSample(uint16_t horizontal, uint16_t vertical, uint8_t valid,
                              uint32_t sequence, int64_t receivedUs, int64_t activeSampleUs = 0);
void mirrorSensorsRadioInvalidate();
void mirrorSensorsRadioRejected();

// 여러 태스크에서 안전하게 사용할 수 있는 센서 상태 복사본을 반환한다.
MirrorSensorSnapshot mirrorSensorsGetSnapshot();

// mV 저장값을 0.01V 단위 정수로 반올림 변환한다.
// 예: 3000mV -> 300(3.00V), 405mV -> 41(0.41V)
constexpr uint16_t sensorMilliVoltsToCentiVolts(uint16_t milliVolts) {
  return static_cast<uint16_t>((milliVolts + 5U) / 10U);
}
