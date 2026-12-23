#pragma once

#include <Arduino.h>

#include "mirror_sensor_protocol.h"

// ============================================================================
// 보조석 미러 위치센서 하드웨어 설정
// ============================================================================
// 두 핀 모두 Wi-Fi와 동시에 사용할 수 있는 ADC1 핀을 사용한다.
// 실제 PCB 배선이 정해지면 아래 두 값만 변경하면 된다.
constexpr uint8_t RIGHT_HORIZONTAL_SENSOR_PIN = 6; 
constexpr uint8_t RIGHT_VERTICAL_SENSOR_PIN = 5;    

// ESP32-S3-Zero의 GPIO21에 연결된 WS2812 계열 내장 RGB LED 설정이다.
// 부팅/통신 대기·두절은 빨강, 운전석과 정상 통신은 파랑, 보조석 AP는 초록이다.
constexpr uint8_t STATUS_LED_PIN = 21;
constexpr uint8_t STATUS_LED_PIXEL_COUNT = 1;
constexpr uint8_t STATUS_LED_BRIGHTNESS = 20;

// 메인 보드와 보조석 보드는 반드시 같은 Wi-Fi 채널을 사용해야 한다.
constexpr uint8_t ESPNOW_CHANNEL = 1;

// AP OTA는 평상시 꺼져 있으며 requestStartApMode() 호출 때만 시작한다.
// AP는 ESP-NOW와 같은 채널을 사용한다. SSID는 최대 32byte이고 WPA2
// 비밀번호는 8~63byte여야 하므로 아래 범위를 벗어나면 컴파일을 차단한다.
constexpr char AP_OTA_SSID[] = "5N-PassengerMirror-OTA";
constexpr char AP_OTA_PASSWORD[] = "ChangeMe-Passenger";  // 설치 전 변경 권장, 8~63byte
constexpr uint16_t AP_OTA_SERVER_PORT = 80;       // HTTP 서버 포트
constexpr uint8_t AP_OTA_MAX_CONNECTIONS = 1;    // 동시 접속 허용 수, count
constexpr uint32_t AP_OTA_SERVICE_PERIOD_MS = 20; // 웹 요청 확인주기, ms
constexpr uint32_t AP_OTA_RESTART_DELAY_MS = 900; // 웹 응답 전송 후 재부팅 대기, ms
constexpr uint32_t AP_OTA_AUTO_RESTART_TIMEOUT_MS =
    5UL * 60UL * 1000UL;  // AP 시작 후 자동 재부팅, 5분
constexpr uint32_t AP_OTA_UPLOAD_IDLE_TIMEOUT_MS = 30UL * 1000UL;
constexpr uint32_t AP_OTA_UPLOAD_TOTAL_TIMEOUT_MS = 5UL * 60UL * 1000UL;

// OTA 태스크는 평상시 알림 대기 상태이며 AP가 활성화된 동안에만
// 웹 요청을 처리한다. 센서 송신 태스크(Core 1)와 분리하기 위해 Core 0을 쓴다.
constexpr BaseType_t AP_OTA_TASK_CORE = 0;
constexpr UBaseType_t AP_OTA_TASK_PRIORITY = 3;
constexpr uint32_t AP_OTA_TASK_STACK = 6144;  // 바이트

static_assert(sizeof(AP_OTA_SSID) - 1U <= 32U,
              "AP OTA SSID must not exceed 32 bytes");
static_assert(sizeof(AP_OTA_PASSWORD) - 1U >= 8U &&
                  sizeof(AP_OTA_PASSWORD) - 1U <= 63U,
              "AP OTA WPA2 password must contain 8..63 bytes");
static_assert(AP_OTA_SERVER_PORT > 0,
              "AP OTA HTTP server port must be greater than zero");
static_assert(AP_OTA_MAX_CONNECTIONS > 0 && AP_OTA_MAX_CONNECTIONS <= 4,
              "AP OTA connection count must be in the range 1..4");
static_assert(AP_OTA_SERVICE_PERIOD_MS > 0 &&
                  AP_OTA_RESTART_DELAY_MS > 0,
              "AP OTA timing values must be greater than zero");
static_assert(AP_OTA_AUTO_RESTART_TIMEOUT_MS > AP_OTA_RESTART_DELAY_MS,
              "AP OTA timeout must exceed the success restart delay");
static_assert(AP_OTA_UPLOAD_IDLE_TIMEOUT_MS > AP_OTA_RESTART_DELAY_MS &&
                  AP_OTA_UPLOAD_TOTAL_TIMEOUT_MS >= AP_OTA_UPLOAD_IDLE_TIMEOUT_MS,
              "AP OTA upload timeout bounds are invalid");
static_assert(AP_OTA_TASK_CORE == 0 || AP_OTA_TASK_CORE == 1,
              "ESP32-S3 AP OTA task core must be either 0 or 1");
static_assert(AP_OTA_TASK_PRIORITY > 0 && AP_OTA_TASK_STACK >= 4096,
              "AP OTA task resources are below the supported minimum");

// 메인 보드 프로젝트의 RIGHT_SENSOR_NODE_MAC와 동일한 주소다.
// 메인 보드에서 이 값을 변경하면 이곳도 반드시 함께 변경해야 한다.
// 02로 시작하는 주소는 사용자가 로컬에서 지정할 수 있는 유니캐스트 주소다.
constexpr uint8_t PASSENGER_SENSOR_STA_MAC[6] = {
    0x02, 0x00, 0x00, 0x00, 0x02, 0x01};

// 테스트와 디버깅 화면에서 현재 상태를 한 번에 읽기 위한 복사본이다.
struct PassengerMirrorSensorSnapshot {
  uint16_t horizontalMv;
  uint16_t verticalMv;
  uint16_t transmitPeriodMs;
  bool masterKnown;
  uint32_t sensorSequence;
  uint32_t sentPacketCount;
  uint32_t sendFailureCount;
  uint32_t receivedCommandCount;
  uint32_t rejectedCommandCount;
  uint32_t droppedCommandCount;
  uint32_t sentAckCount;
  uint32_t ackFailureCount;
  bool communicationWatchdogArmed;
  bool waitingAfterEspNowReinit;
  uint32_t lastMasterCommunicationMs;
  uint32_t espNowReinitCount;
  uint32_t lastMeasurementDurationUs;
  uint32_t measurementOverrunCount;
};

// ADC 측정 태스크와 이벤트 기반 RF 소유 태스크를 초기화한다.
bool passengerMirrorSensorsBegin();

// 여러 실행 문맥에서 안전하게 읽을 수 있는 상태 복사본을 반환한다.
PassengerMirrorSensorSnapshot passengerMirrorSensorsGetSnapshot();

struct PassengerAdcSample {
  uint16_t horizontalMv, verticalMv;
  uint8_t validMask;
  uint32_t sequence, token;
  int64_t atUs;
};
void passengerMirrorSensorsRequestSample(uint32_t token);
PassengerAdcSample passengerMirrorSensorsLatestSample();
void passengerMirrorSensorsSetPeriod(uint16_t periodMs);
