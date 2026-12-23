#pragma once

#include <Arduino.h>
#include <driver/gpio.h>

// ============================================================================
// 5N 오토미러 통합 조정 설정
// ============================================================================
// 실차 설치와 디버깅 중 바꿀 가능성이 있는 값을 한곳에 모은 파일이다.
//
// 단위 표기:
//   _MS       밀리초(ms)
//   _US       마이크로초(us)
//   _MV       밀리볼트(mV)
//   _KBPS     CAN 통신속도(kbit/s)
//   _STACK    ESP32 FreeRTOS 태스크 스택 크기(byte)
//   _COUNT    횟수 또는 개수
//
// 주의:
// - ESP-NOW 채널, Active/Idle 주기는 조수석 센서 보드와 동일해야 한다.
// - CAN ID/명령값/기어값은 실차 로그로 확인하기 전까지 임의로 바꾸지 않는다.
// - MAC과 GPIO는 최종 PCB 및 실물 보드 확인 후 수정한다.

// ============================================================================
// 1. 디버그 및 메인 루프
// ============================================================================

// 1이면 LOG/USB Serial 활성, 0이면 로그 코드를 컴파일에서 제거한다.
// platformio.ini에서 -DUSE_DEBUG_LOG=1을 지정하면 그 값이 우선한다.
// 0/1 이외의 값은 사용하지 않는다. 실차 타이밍 시험에서는 로그 부하 때문에
// CAN 송신 시각이 흔들릴 수 있으므로 필요한 경우에만 1로 둔다.
#ifndef USE_DEBUG_LOG
#define USE_DEBUG_LOG 0
#endif

// DEBUG_SERIAL_BAUD는 platformio.ini의 monitor_speed와 반드시 같아야 글자가 깨지지 않는다.
constexpr uint32_t DEBUG_SERIAL_BAUD = 115200;       // USB Serial 속도, baud
constexpr uint32_t DEBUG_SERIAL_STARTUP_DELAY_MS = 300;  // USB 연결 안정화 대기, ms
// 아래 두 delay는 0으로 두지 않는다. 0이면 유휴/오류 루프가 CPU를 계속 점유한다.
constexpr uint32_t MAIN_LOOP_DELAY_MS = 100;         // 상태 LED 확인/loop() 휴식주기, ms
constexpr uint32_t FATAL_ERROR_DELAY_MS = 1000;      // 치명 오류 정지 루프 주기, ms

// ============================================================================
// 2. 하드웨어 핀과 ESP-NOW 설치값
// ============================================================================

// 네 GPIO는 서로 겹치면 안 된다. 센서 핀은 ESP32-S3 ADC 사용 가능 핀이어야 하며,
// 최종 PCB에서는 USB/JTAG/부트 스트랩 기능과 충돌하지 않는지도 확인한다.
constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_12;  // 외부 CAN 트랜시버 TXD 연결 GPIO
constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_11;  // 외부 CAN 트랜시버 RXD 연결 GPIO

constexpr uint8_t LEFT_HORIZONTAL_SENSOR_PIN = 5;  // 운전석 좌우 위치센서 ADC GPIO
constexpr uint8_t LEFT_VERTICAL_SENSOR_PIN = 6;    // 운전석 상하 위치센서 ADC GPIO

// ESP32-S3-Zero의 GPIO21에 연결된 WS2812 계열 내장 RGB LED 설정이다.
// 부팅/통신 대기·두절은 빨강, 정상 통신은 파랑, 운전석 OTA AP는 초록이다.
constexpr uint8_t STATUS_LED_PIN = 21;
constexpr uint8_t STATUS_LED_PIXEL_COUNT = 1;
constexpr uint8_t STATUS_LED_BRIGHTNESS = 20;

// 조수석 센서 보드의 Wi-Fi STA MAC. 설치 후 실제 MAC으로 반드시 교체한다.
// 브로드캐스트 FF:FF:FF:FF:FF:FF 또는 멀티캐스트 주소는 사용할 수 없다.
// 임의 지정 MAC은 첫 바이트를 0x02처럼 locally-administered unicast로 사용한다.
constexpr uint8_t RIGHT_SENSOR_NODE_MAC[6] = {
    0x02, 0x00, 0x00, 0x00, 0x02, 0x01};

// 양쪽 ESP32가 반드시 같은 채널을 사용해야 한다. 허용범위 1~13이며,
// 국가별 허용 채널을 벗어나면 안 된다. OTA/AP도 가능하면 같은 채널을 사용한다.
constexpr uint8_t ESPNOW_CHANNEL = 1;

// AP OTA는 평상시 꺼져 있으며 requestStartApMode() 호출 때만 시작한다.
// AP는 ESP-NOW와 같은 2.4GHz 채널을 사용하므로 별도 채널값을 두지 않는다.
// SSID는 최대 32byte, WPA2 비밀번호는 8~63byte여야 한다. 비밀번호를 8byte
// 미만으로 줄이면 AP 생성이 실패하거나 의도치 않은 개방형 AP가 될 수 있다.
constexpr char AP_OTA_SSID[] = "5N-DriverMirror-OTA";
constexpr char AP_RECOVERY_SSID[] = "5N-DriverMirror-Recovery";
constexpr char AP_OTA_PASSWORD[] = "ChangeMe-Driver";  // 설치 전 변경 권장, 8~63byte
// 단독 AP mode로 웹 화면출력 화면 테스트 용 플래그.  
constexpr bool TEMP_BOOT_DRIVER_AP = false;

constexpr uint16_t AP_OTA_SERVER_PORT = 80;       // HTTP 서버 포트
constexpr uint8_t AP_OTA_MAX_CONNECTIONS = 1;    // 동시 접속 허용 수, count
constexpr uint32_t AP_OTA_SERVICE_PERIOD_MS = 20; // 웹 요청 확인주기, ms
constexpr uint32_t AP_OTA_RESTART_DELAY_MS = 900; // 웹 응답 전송 후 재부팅 대기, ms
constexpr uint32_t AP_OTA_AUTO_RESTART_TIMEOUT_MS = 5UL * 60UL * 1000UL; // AP 시작 후 자동 재부팅, 5분

// 기어 P에서 운전석/조수석 끝 위치를 반복 선택하면 AP 대상 보드를 결정한다.
// 중간 중립은 횟수에서 제외하고, 판정 순간 중립이면 요청을 취소한다.
constexpr uint32_t AP_TRIGGER_WINDOW_MS = 8000;        // 레버 조작 판정시간, 8초
constexpr uint8_t AP_TRIGGER_VALID_POSITION_COUNT = 5; // 초기 끝 위치 포함 유효 횟수
constexpr uint8_t AP_RECOVERY_TOGGLE_COUNT = 5;        // N에서 실제 좌우 전환 횟수
constexpr uint32_t AP_ENTRY_IDLE_WAIT_TIMEOUT_MS = 30000; // 대상 확정 후 정상 대기까지 최대 30초

// ============================================================================
// 3. 차량 CAN 프로토콜과 드라이버 설정
// ============================================================================

// 현재 TWAI 타이밍 코드는 500kbps 전용이다. 다른 값을 쓰려면 can_bus.cpp의
// TWAI_TIMING_CONFIG도 함께 변경해야 하므로 여기만 바꾸면 컴파일을 차단한다.
constexpr uint32_t CAN_BITRATE_KBPS = 500;  // 차량 CAN 통신속도, kbit/s
constexpr uint32_t CAN_ID_MIRROR_STD = 0x401;      // 미러 표준 11-bit CAN ID
constexpr uint32_t CAN_ID_GEAR_EXT = 0x00C03504;   // 기어 확장 29-bit CAN ID

// 두 큐는 최소 1이어야 한다. RX를 너무 줄이면 순간 버스 부하에서 프레임이
// 유실된다. TX=1은 오래된 미러 명령이 누적되어 뒤늦게 몰리는 것을 방지하므로,
// 특별한 이유 없이 늘리지 않는다.
constexpr uint16_t CAN_RX_QUEUE_LENGTH = 64;  // TWAI 수신 큐 프레임 개수
constexpr uint16_t CAN_TX_QUEUE_LENGTH = 1;   // TWAI 송신 큐 프레임 개수

// CAN ID 0x401에서 레버/명령이 들어가는 바이트 위치와 고정 페이로드 값.
// Classic CAN DLC는 최대 8이며 두 byte index는 반드시 DLC보다 작고 서로 달라야 한다.
constexpr uint8_t MIRROR_FRAME_DLC = 8;             // 송신 프레임 길이, byte
constexpr uint8_t MIRROR_COMMAND_BYTE_INDEX = 3;    // 미러 명령 byte index
constexpr uint8_t MIRROR_FIXED_BYTE_INDEX = 4;      // 고정값 byte index
constexpr uint8_t MIRROR_FIXED_BYTE_VALUE = 0x04;   // data[4] 고정값

// 미러 선택 레버: 좌측은 AUTO P1, 중앙은 AUTO OFF, 우측은 AUTO P2다.
// R에서는 수동 조정 전 P1/P2 변경을 즉시 반영한다. 완료 후 방향키로 조정을
// 시작하면 해당 프로필을 고정하고 레버는 조정할 미러를 선택한다. R의 중앙은 세션 유지.
// 아래 이름은 실제 좌우 선택 위치와 기존 AP 대상 판정을 위해 유지한다.
constexpr uint8_t MIRROR_SWITCH_DRIVER_AUTO = 0x01;
constexpr uint8_t MIRROR_SWITCH_NEUTRAL = 0x02;
constexpr uint8_t MIRROR_SWITCH_PASSENGER = 0x03;

// 기어 data[0] 상태값. 네 값을 겹치게 설정하면 R 진입/해제 edge가 잘못 판정된다.
constexpr uint8_t GEAR_STATE_PARK = 0x00;
constexpr uint8_t GEAR_STATE_DRIVE = 0x05;
constexpr uint8_t GEAR_STATE_NEUTRAL = 0x06;
constexpr uint8_t GEAR_STATE_REVERSE = 0x07;

// CAN ID 0x401 data[3]에 넣는 좌/우 미러 실제 구동 명령값.
// 레버 상태값과 겹치거나 명령끼리 겹치면 오동작하므로 실차 확인값을 유지한다.
constexpr uint8_t MIRROR_COMMAND_LEFT_UP = 0x09;
constexpr uint8_t MIRROR_COMMAND_LEFT_DOWN = 0x11;
constexpr uint8_t MIRROR_COMMAND_LEFT_LEFT = 0x19;
constexpr uint8_t MIRROR_COMMAND_LEFT_RIGHT = 0x21;
constexpr uint8_t MIRROR_COMMAND_RIGHT_UP = 0x0B;
constexpr uint8_t MIRROR_COMMAND_RIGHT_DOWN = 0x13;
constexpr uint8_t MIRROR_COMMAND_RIGHT_LEFT = 0x1B;
constexpr uint8_t MIRROR_COMMAND_RIGHT_RIGHT = 0x23;

// ============================================================================
// 4. 위치센서 측정과 ESP-NOW 통신
// ============================================================================

// MIRROR_SENSOR_IDLE_PERIOD_MS은 통신 절전시간 설정이며 보조석에 이시간이 통보되며 약속이 실시간 이루어진다.
constexpr uint16_t MIRROR_SENSOR_ACTIVE_PERIOD_MS = 20;  // 틸트 세션 측정/송신주기, ms
constexpr uint16_t MIRROR_SENSOR_IDLE_PERIOD_MS = 500;   // 대기 측정/송신주기, ms

// ADC 해상도/감쇠는 목표 센서 전압 범위를 모두 포함해야 한다. 해상도를 올려도
// 실제 ADC 잡음이 줄지는 않으며, 감쇠를 낮춰 입력범위를 넘기면 값이 포화된다.
constexpr uint8_t ADC_RESOLUTION_BITS = 12;          // 운전석 ADC 해상도, bit
constexpr adc_attenuation_t ADC_ATTENUATION = ADC_11db;  // 약 0~3.1V 측정 감쇠
// 각 채널을 홀수 횟수로 측정하고 전압 크기순 중앙값을 사용해 순간적인 이상값을 줄인다.
// 수평·수직 한 쌍을 읽은 뒤 대기한다. 전체 측정시간이 Active 주기를 넘으면 overrun이 기록된다.
constexpr uint8_t ADC_SAMPLES_PER_UPDATE = 7;        // 채널별 중앙값 측정 횟수, count
constexpr uint32_t ADC_INTER_SAMPLE_DELAY_US = 200;  // 수평·수직 한 쌍 측정 뒤 대기, us

// 조수석 센서 stale 시간 = 현재 센서주기 × 아래 배수.
// Active 기본값은 20ms × 5 = 100ms, Idle은 500ms × 5 = 2500ms다.
// 3 미만이면 한두 프레임 유실에도 쉽게 invalid가 된다. 지나치게 키우면 통신이
// 끊긴 뒤에도 오래된 센서값을 더 오래 정상값으로 사용하므로 안전성이 낮아진다.
constexpr uint8_t RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER = 5;

// 보조석 자동설정 시험 9~16번에만 적용한다. 원래 측정 시각을 사용한다.
constexpr uint32_t AUTO_TUNE_RIGHT_MAX_AGE_US = 300000;  // 자동 튜닝 준비 및 1~20번 전체에서 보조석 패킷 지연 허용, us.
constexpr uint32_t AUTO_TUNE_RIGHT_MAX_GAP_US = 200000;  // 일반 및 안정화 구간의 샘플 간격.
constexpr uint32_t AUTO_TUNE_RIGHT_TX_GAP_US = 100000;   // 마지막 CAN 송신 시점의 보간값.

// RF 재시도와 복구 설정은 master_radio_config.h에서만 관리한다.

// ============================================================================
// 5. 미러 위치제어 실차 조정값
// ============================================================================

// 좌/우 미러가 65ms 교대 슬롯을 사용하므로 같은 미러는 기본 130ms마다 송신된다.
constexpr uint32_t MIRROR_TX_SLOT_INTERVAL_MS = 65;  // 좌우 교대 CAN 슬롯, ms

// NVS 튜닝 저장값이 없을 때 사용하는 방향별 선행 정지량 32mV.
// AP 수동 저장 또는 자동설정 성공 시 저장한 값을 우선 적용한다. [왼쪽/오른쪽][수평/수직].
// 증가 방향은 목표-보정값, 감소 방향은 목표+보정값에서 정지한다.
// {{수평증가, 수평감소}, {수직증가, 수직감소}}, // 운전석,   수직 상향, 수평 우향은 증가 방향이다.
// {{수평증가, 수평감소}, {수직증가, 수직감소}}, // 보조석
struct LeadStopOffset { uint16_t increasingMv; uint16_t decreasingMv; };
constexpr LeadStopOffset LEAD_STOP_MV[2][2] = {
    {{32, 32}, {32, 32}},  // 운전석 수평, 수직의 증가/감소 방향
    {{32, 32}, {32, 32}},  // 보조석 수평, 수직의 증가/감소 방향
};

// 아래 값은 저장된 튜닝값이 없을 때 사용하는 기본값이며, NVS 저장값이 있으면 그 값을 우선 적용한다.
// 자동설정에 성공하면 실측값으로 아래 이동 및 학습 기준을 다시 계산한다.
// 각 축 시작 시 원래 목표와의 절대 오차가 이 값 이하면 최초 추종을 생략하고 안정화 후 추가 보정만 판단한다.
// 0이면 목표와 정확히 같을 때만 생략한다. 자동설정 성공 시 1프레임 측정 이동량 × 1.8을 저장한다.
constexpr uint16_t INITIAL_TRACKING_SKIP_MV = 32;

// 최초 추종 또는 생략 후 안정화된 위치의 절대 오차가 이 값 이하면 추가 보정하지 않는다.
// 자동설정 성공 시 1프레임 측정 이동량의 1/2을 저장한다. 단위: mV.
constexpr uint16_t FINAL_NO_CORRECTION_MV = 9;

// 추가 보정이 필요한 오차가 이 값 이하면 1프레임, 이 값을 초과하면 2프레임으로 보정한다.
// 자동설정 성공 시 1프레임 측정 이동량 × 1.5를 저장한다. 단위: mV.
constexpr uint16_t FINAL_TWO_FRAME_THRESHOLD_MV = 27;

// 선행 정지 학습 설정. AP에서 저장한 ON/OFF를 재부팅 후 적용한다.
// 아래 기본 ON/OFF는 NVS에 설정이 없을 때만 사용한다. 설정 기본값은 ON이다.
// OFF에서는 학습 데이터 접근/집계/적용을 생략하고 LEAD_STOP_MV만 사용한다.
constexpr bool LEAD_STOP_LEARNING_DEFAULT_ENABLED = true;

// 첫번째 이동후 측정전압과 목표전압의 차이, 설정된 값 초과 또는 미달이 되어야 학습실시
constexpr uint16_t LEAD_STOP_LEARNING_OVERSHOOT_THRESHOLD_MV = 9;
constexpr uint16_t LEAD_STOP_LEARNING_UNDERSHOOT_THRESHOLD_MV = 9;

// 같은 방향의 유효 결과가 연속 3회이면 기존 학습 보정값에 설정된mV를 가감한다.
// 반대 결과는 새 방향의 첫 1회로 센다. 정상 범위이면 연속 기록을 초기화한다.
// 초기화 대상은 횟수뿐이다. 학습 보정값은 누적 유지하고 다음 이동부터 적용한다.
// 좌우 x 수평/수직 x 증가/감소의 8개 항목을 독립 관리하며 프로필 간 공유한다.
// 판정 결과는 RAM에 보관하고 해당 이동 정상 완료 후 변경된 상태만 NVS에 저장한다.
constexpr uint8_t LEAD_STOP_LEARNING_REQUIRED_STREAK = 3;  // 연속 판정 횟수
constexpr uint16_t LEAD_STOP_LEARNING_STEP_MV = 4;

// 실차에서 명령 방향과 센서 전압 증감 관계가 반대이면 false로 바꾼다.
constexpr bool LEFT_UP_COMMAND_INCREASES_VOLTAGE = true;
constexpr bool LEFT_RIGHT_COMMAND_INCREASES_VOLTAGE = true;
// 보조석 실측: 상향 및 우측 이동 시 센서 전압이 감소한다.
constexpr bool RIGHT_UP_COMMAND_INCREASES_VOLTAGE = false;
constexpr bool RIGHT_RIGHT_COMMAND_INCREASES_VOLTAGE = false;

// 각 축 시작 시 INITIAL_TRACKING_SKIP_MV(또는 저장값) 이내이면 최초 추종을 생략한다.
// 범위 밖에서 시작한 최초 추종에는 목표 진입 범위/연속 샘플 판정을 두지 않는다.
// 보정된 정지 기준을 한 번 도달/통과하면 차단하고 아래 시간만큼 안정화한다.
// 이 대기 뒤 원래 목표와의 오차를 측정하여 단발 추가 보정 횟수를 결정한다.
constexpr uint32_t INITIAL_MOVE_SETTLE_TIME_MS = 195; // 최초 추종 정지 후 안정화, ms

// 자동 이동 중 축별 리미트 판정. 관찰 전압의 최댓값−최솟값이 이 값 이상이면 횟수를 초기화한다.
// 값을 높이면 더 큰 전압 흔들림도 정체로 인정한다.
constexpr uint16_t AXIS_LIMIT_CHANGE_MV = 15;  // mV
// 실제 추종 프레임 송신 후 새 센서값으로 정체를 확인한 연속 횟수.
// 값을 높이면 더 오래 확인한다. 횟수에 도달하면 해당 축만 완료 처리하고 추가 보정을 생략한다.
constexpr uint8_t AXIS_LIMIT_FRAMES = 4;

// 좌우의 추가 보정 프레임이 모두 처리된 뒤 마지막 송신 요청 시각부터 센다.
// 수직 보정 후 다음 수평축 진행, 수평 보정 후 전체 완료에 공통 사용한다.
// 50ms는 실차에서 조정할 초기값이며 실제 모터 정지 완료를 보장하지 않는다.
constexpr uint32_t CORRECTION_SETTLE_TIME_MS = 20; // 추가 보정 송신 후 대기, ms

// 상하/좌우 이동과 최초 추종·추가 보정의 안정화 시간을 모두 포함한다.
// 두 축 모두 추가 보정하는 경우의 대기 합보다 길어야 하며 이동시간 여유도 필요하다.
constexpr uint32_t CONTROL_MAX_ACTIVE_TIME_MS = 12000;  // 한 번의 하향/복귀 최대시간, ms

// Active ACK 재시도 전체시간보다 길어야 한다. 너무 짧으면 통신은 정상인데 첫
// 센서 샘플을 기다리는 중 Fault가 될 수 있고, 너무 길면 단절 시 Active 유지가 길어진다.
constexpr uint32_t SENSOR_PREPARATION_TIMEOUT_MS = 10000;  // ACK 후 센서 준비 최대시간, ms

// 실제 R 프레임 주기의 여러 배보다 길어야 정상 프레임 지연을 R 해제로 오판하지
// 않는다. 현재 안전정책상 CONTROL_MAX_ACTIVE_TIME_MS보다 짧게 두어 기어 통신단절을
// 모터 동작 Fault보다 먼저 감지하고 저장된 Normal 복귀를 시도한다.
// 실차 기어 프레임 주기는 100ms다. 5000ms는 50회 수신 주기에 해당한다.
constexpr uint32_t REVERSE_GEAR_STALE_TIMEOUT_MS = 5000;   // 마지막 R 갱신 허용시간, ms

// Normal Idle에서 마지막 실제 방향키 CAN 입력 후 이 시간 동안 추가 입력이 없으면
// 현재 네 축 위치를 선택된 프로필의 Normal 목표로 저장하고 수동조정을 끝낸다.
constexpr uint32_t NORMAL_MANUAL_ADJUST_IDLE_TIMEOUT_MS = 5000;

// 1ms 이상이고 Active 센서주기 이하를 권장한다. MIRROR_TX_SLOT_INTERVAL_MS보다
// 짧아야 다음 송신 전에 정지 판정을 반영할 수 있다. 너무 짧으면 CPU만 더 사용한다.
constexpr uint32_t CONTROL_TASK_PERIOD_MS = 20;     // 위치제어 상태 확인주기, ms

// ============================================================================
// 6. FreeRTOS 태스크, 큐와 하드웨어 타이머
// ============================================================================

// ESP32-S3 듀얼코어에서 0 또는 1만 허용한다. 현재 Core 0은 Wi-Fi/ESP-NOW,
// Core 1은 CAN/ADC/미러제어로 분리하므로 특별한 부하 근거 없이 0으로 바꾸지 않는다.
constexpr BaseType_t MIRROR_TASK_CORE = 1;  // 모든 실시간 태스크 고정 CPU core

// 숫자가 클수록 우선순위가 높다. 아래 순서는 TX > CAN RX > CAN 경보 > 제어 > 센서로
// 유지해야 모터 송신과 CAN 수신이 ADC 측정보다 먼저 처리된다. 동일/역전시키지 않는다.
constexpr UBaseType_t MIRROR_TX_TASK_PRIORITY = 12;
constexpr UBaseType_t CAN_RX_TASK_PRIORITY = 10;
constexpr UBaseType_t CAN_ALERT_TASK_PRIORITY = 9;
constexpr UBaseType_t MIRROR_CONTROL_TASK_PRIORITY = 8;
constexpr UBaseType_t SENSOR_TASK_PRIORITY = 5;

// 스택은 0보다 커야 한다. 너무 줄이면 불규칙 재부팅/메모리 손상이 발생할 수 있다.
// 실차 로그에서 uxTaskGetStackHighWaterMark 계측 없이 임의로 줄이지 않는다.
// 지나치게 늘리면 동작은 같지만 사용 가능한 DRAM이 줄어든다.
constexpr uint32_t MIRROR_TX_TASK_STACK = 3072;       // byte
constexpr uint32_t MIRROR_CONTROL_TASK_STACK = 5120;  // byte
constexpr uint32_t CAN_RX_TASK_STACK = 4096;          // byte
constexpr uint32_t CAN_ALERT_TASK_STACK = 3072;       // byte
constexpr uint32_t SENSOR_TASK_STACK = 4096;          // byte

// AP OTA 태스크는 평상시 notification 대기 상태라 CPU를 사용하지 않는다.
// 활성화 시 웹 처리와 플래시 쓰기를 담당하며, 실시간 미러 제어와 분리하기 위해
// Core 0 및 낮은 우선순위를 사용한다. 스택을 지나치게 줄이면 큰 HTTP 요청을
// 처리하는 중 stack overflow가 발생할 수 있으므로 실측 전에는 6144byte를 유지한다.
constexpr BaseType_t AP_OTA_TASK_CORE = 0;
constexpr UBaseType_t AP_OTA_TASK_PRIORITY = 3;
constexpr uint32_t AP_OTA_TASK_STACK = 8192;  // bytes

// 현재 Arduino-ESP32 API에서 사용할 수 있는 번호는 0~3이며 다른 라이브러리의
// 하드웨어 타이머와 중복되면 안 된다.
constexpr uint8_t MIRROR_HARDWARE_TIMER_NUMBER = 0;  // ESP32 하드웨어 타이머 번호

// 잘못된 조합을 컴파일 단계에서 차단한다.
static_assert(USE_DEBUG_LOG == 0 || USE_DEBUG_LOG == 1,
              "USE_DEBUG_LOG must be either 0 or 1");
static_assert(DEBUG_SERIAL_BAUD > 0,
              "Serial baud rate must be greater than zero");
static_assert(MAIN_LOOP_DELAY_MS > 0 && FATAL_ERROR_DELAY_MS > 0,
              "Loop delays must be greater than zero");
static_assert(static_cast<int>(CAN_TX_PIN) != static_cast<int>(CAN_RX_PIN),
              "CAN TX and RX pins must be different");
static_assert(LEFT_HORIZONTAL_SENSOR_PIN != LEFT_VERTICAL_SENSOR_PIN,
              "Left horizontal and vertical ADC pins must be different");
static_assert(LEFT_HORIZONTAL_SENSOR_PIN != static_cast<uint8_t>(CAN_TX_PIN) &&
                  LEFT_HORIZONTAL_SENSOR_PIN != static_cast<uint8_t>(CAN_RX_PIN) &&
                  LEFT_VERTICAL_SENSOR_PIN != static_cast<uint8_t>(CAN_TX_PIN) &&
                  LEFT_VERTICAL_SENSOR_PIN != static_cast<uint8_t>(CAN_RX_PIN),
              "ADC sensor pins must not overlap CAN pins");
static_assert(ESPNOW_CHANNEL >= 1 && ESPNOW_CHANNEL <= 13,
              "ESP-NOW channel must be in the 2.4GHz channel range 1..13");
static_assert(sizeof(AP_OTA_SSID) - 1U <= 32U,
              "AP OTA SSID must not exceed 32 bytes");
static_assert(sizeof(AP_OTA_PASSWORD) - 1U >= 8U &&
                  sizeof(AP_OTA_PASSWORD) - 1U <= 63U,
              "AP OTA WPA2 password must contain 8..63 bytes");
static_assert(AP_OTA_SERVER_PORT > 0,
              "AP OTA HTTP server port must be greater than zero");
static_assert(AP_OTA_MAX_CONNECTIONS > 0 && AP_OTA_MAX_CONNECTIONS <= 4,
              "AP OTA connection count must be in the range 1..4");
static_assert(AP_OTA_SERVICE_PERIOD_MS > 0,
              "AP OTA service period must be greater than zero");
static_assert(AP_OTA_RESTART_DELAY_MS > 0,
              "AP OTA restart delay must be greater than zero");
static_assert(AP_OTA_AUTO_RESTART_TIMEOUT_MS > AP_OTA_RESTART_DELAY_MS,
              "AP OTA timeout must exceed the success restart delay");
static_assert(AP_TRIGGER_WINDOW_MS > 0,
              "AP trigger window must be greater than zero");
static_assert(AP_ENTRY_IDLE_WAIT_TIMEOUT_MS >= CONTROL_MAX_ACTIVE_TIME_MS &&
                  AP_ENTRY_IDLE_WAIT_TIMEOUT_MS < 0x80000000UL,
              "AP Idle wait must allow a control operation and use wrap-safe timing");
static_assert(AP_TRIGGER_VALID_POSITION_COUNT >= 2,
              "AP trigger must require at least two valid positions");
static_assert(CAN_BITRATE_KBPS == 500,
              "Current TWAI timing implementation supports 500kbps only");
static_assert(CAN_ID_MIRROR_STD <= 0x7FF,
              "Standard CAN identifier must fit in 11 bits");
static_assert(CAN_ID_GEAR_EXT <= 0x1FFFFFFF,
              "Extended CAN identifier must fit in 29 bits");
static_assert(CAN_RX_QUEUE_LENGTH > 0 && CAN_TX_QUEUE_LENGTH > 0,
              "CAN queue lengths must be greater than zero");
static_assert(MIRROR_FRAME_DLC > 0 && MIRROR_FRAME_DLC <= 8,
              "Classic CAN payload length must be in the range 1..8");
static_assert(MIRROR_COMMAND_BYTE_INDEX < MIRROR_FRAME_DLC &&
                  MIRROR_FIXED_BYTE_INDEX < MIRROR_FRAME_DLC,
              "CAN byte indices must be inside the configured payload");
static_assert(MIRROR_COMMAND_BYTE_INDEX != MIRROR_FIXED_BYTE_INDEX,
              "CAN command and fixed bytes must use different positions");
static_assert(MIRROR_SENSOR_ACTIVE_PERIOD_MS > 0,
              "Active sensor period must be greater than zero");
static_assert(MIRROR_SENSOR_IDLE_PERIOD_MS >
                  MIRROR_SENSOR_ACTIVE_PERIOD_MS,
              "Idle sensor period must be slower than Active period");
static_assert(ADC_SAMPLES_PER_UPDATE > 0 && ADC_SAMPLES_PER_UPDATE % 2U == 1U,
              "ADC median requires a positive odd sample count");
static_assert(RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER >= 3,
              "Stale allowance must tolerate at least two missing packets");
static_assert(MIRROR_TX_SLOT_INTERVAL_MS > CONTROL_TASK_PERIOD_MS,
              "Mirror TX slot must be longer than the control task period");
static_assert(LEAD_STOP_LEARNING_REQUIRED_STREAK > 0,
              "Learning requires at least one consecutive result");
static_assert(LEAD_STOP_LEARNING_STEP_MV > 0,
              "Learning adjustment step must be greater than zero");
static_assert(FINAL_TWO_FRAME_THRESHOLD_MV > FINAL_NO_CORRECTION_MV,
              "Two-frame threshold must exceed the no-correction threshold");
static_assert(INITIAL_MOVE_SETTLE_TIME_MS > 0 && CORRECTION_SETTLE_TIME_MS > 0,
              "Initial-move and correction settle times must be greater than zero");
static_assert(CONTROL_MAX_ACTIVE_TIME_MS >
                  2ULL * INITIAL_MOVE_SETTLE_TIME_MS + 2ULL * CORRECTION_SETTLE_TIME_MS,
              "Control timeout must allow initial and correction settling on both axes");
static_assert(REVERSE_GEAR_STALE_TIMEOUT_MS < CONTROL_MAX_ACTIVE_TIME_MS,
              "Reverse gear stale timeout must precede motor fault timeout");
static_assert(NORMAL_MANUAL_ADJUST_IDLE_TIMEOUT_MS > CONTROL_TASK_PERIOD_MS,
              "Manual adjustment timeout must exceed the control period");
static_assert(CONTROL_TASK_PERIOD_MS > 0 &&
                  CONTROL_TASK_PERIOD_MS <= MIRROR_SENSOR_ACTIVE_PERIOD_MS,
              "Control task must run at least as often as Active sensor updates");
static_assert(MIRROR_TASK_CORE == 0 || MIRROR_TASK_CORE == 1,
              "ESP32-S3 task core must be either 0 or 1");
static_assert(MIRROR_TX_TASK_PRIORITY > CAN_RX_TASK_PRIORITY &&
                  CAN_RX_TASK_PRIORITY > CAN_ALERT_TASK_PRIORITY &&
                  CAN_ALERT_TASK_PRIORITY > MIRROR_CONTROL_TASK_PRIORITY &&
                  MIRROR_CONTROL_TASK_PRIORITY > SENSOR_TASK_PRIORITY,
              "Task priorities must keep TX > RX > alert > control > sensor");
static_assert(MIRROR_TX_TASK_STACK > 0 &&
                  MIRROR_CONTROL_TASK_STACK > 0 && CAN_RX_TASK_STACK > 0 &&
                  CAN_ALERT_TASK_STACK > 0 && SENSOR_TASK_STACK > 0,
              "Task stack sizes must be greater than zero");
static_assert(MIRROR_HARDWARE_TIMER_NUMBER <= 3,
              "ESP32 hardware timer number must be in the range 0..3");
static_assert(AP_OTA_TASK_CORE == 0 || AP_OTA_TASK_CORE == 1,
              "ESP32-S3 AP OTA task core must be either 0 or 1");
static_assert(AP_OTA_TASK_PRIORITY > 0,
              "AP OTA task priority must be greater than zero");
static_assert(AP_OTA_TASK_STACK >= 4096,
              "AP OTA task stack must be at least 4096 bytes");
