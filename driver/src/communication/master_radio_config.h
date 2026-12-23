#pragma once
#include <stdint.h>
#include "../mirror_config.h"

// 대기 통신 완료 후 즉시 절전하지 않고, 잠시 무선을 유지하고(조수석이 송신한것을 조수석이 콜백수신 하도록 안전마진)
// 설정값 이후 기존 타이머로 절전 처리한다.
constexpr int64_t MASTER_IDLE_ACK_HOLD_US = 3000; // 응답 후 무선 유지(μs)

constexpr int64_t MASTER_IDLE_PERIOD_US = static_cast<int64_t>(MIRROR_SENSOR_IDLE_PERIOD_MS) * 1000; // 대기 통신 주기(μs)
constexpr int64_t MASTER_REPLY_WAIT_US = 5000;                // 단계별 응답 대기(μs)
constexpr int64_t MASTER_CYCLE_BUDGET_US = 30000;             // 통신 회차 제한(μs)
constexpr uint16_t MASTER_SLAVE_LEAD_US = 3000;               // 조수석 선행 기상(μs)
constexpr uint8_t MASTER_MAX_PHASE_ATTEMPTS = 6;              // 단계별 최대 시도 횟수
constexpr uint8_t MASTER_FAILURES_TO_RECOVERY = 3;            // 복구 전환 연속 실패 횟수
// 조수석이 계속 수신 중이라고 가정하지 않고, 한 주기 동안 동기 요청을 10ms 이내 간격으로 보낸다.
constexpr int64_t MASTER_RECOVERY_GAP_US = 5000;              // 복구 요청 간격(μs)
// 처음에는 조수석 한 주기 동안 탐색하고, 이후 설정한 시작 간격으로 반복한다.
constexpr int64_t MASTER_SEARCH_PERIOD_US = 2500000;          // 탐색 시작 간격(μs)
constexpr int64_t MASTER_SEARCH_WINDOW_US = 500000;           // 회당 탐색 시간(μs)
static_assert(MASTER_SEARCH_WINDOW_US >= MASTER_IDLE_PERIOD_US &&
              MASTER_SEARCH_WINDOW_US < MASTER_SEARCH_PERIOD_US, "Discovery coverage and sleep gap");
constexpr int64_t MASTER_TX_CALLBACK_TIMEOUT_US = 100000;     // 송신 완료 알림 제한(μs)
constexpr int64_t MASTER_MODE_REQUEST_TIMEOUT_US = 1000000;   // 활성 모드 협상 제한(μs)
constexpr int64_t MASTER_AP_REQUEST_TIMEOUT_US = 7500000;     // 조수석 설정 모드 협상 제한(μs)
// 조수석의 응답 송신 완료와 설정 모드 전환을 기다린다.
// 인계 중 같은 부팅의 재동기화에는 재시도할 수 있지만, 요청 종료 후에는 반복하지 않는다.
constexpr int64_t MASTER_AP_HANDOFF_US = 1000000;             // 조수석 설정 모드 인계(μs)
constexpr uint32_t MASTER_LOCAL_AP_PREPARE_TIMEOUT_MS = 1500; // 운전석 설정 모드 준비 제한(ms)
constexpr int64_t MASTER_TRANSPORT_REINIT_US = 20000000;      // 무응답 후 무선 재초기화(μs)
constexpr int64_t MASTER_TRANSPORT_REBOOT_US = 20000000;      // 재초기화 후 무응답 재부팅(μs)
constexpr int64_t MASTER_ACTIVE_SILENCE_US = 500000;          // 활성 센서 무수신 제한(μs)
constexpr int64_t MASTER_MAX_SYNC_RTT_US = 20000;             // 동기 왕복시간 상한(μs)
constexpr int64_t MASTER_OFFSET_STEP_LIMIT_US = 500;          // 시각 차이 보정폭 상한(μs)
constexpr int64_t MASTER_OFFSET_OUTLIER_US = 3000;            // 시각 차이 이상값 기준(μs)
constexpr int64_t MASTER_RTT_OUTLIER_MARGIN_US = 3000;        // 왕복시간 이상값 여유(μs)
constexpr uint16_t MASTER_CONFIG_VERSION = 1;                 // 통신 설정 버전
constexpr uint32_t MASTER_RADIO_TASK_STACK = 7168;            // 무선 태스크 스택(바이트)
constexpr uint8_t MASTER_RADIO_TASK_PRIORITY = 18;            // 무선 태스크 우선순위
constexpr uint8_t MASTER_RADIO_TASK_CORE = 0;                 // 무선 태스크 실행 코어
constexpr uint16_t MASTER_BASE_WAKE_INTERVAL_MS = 10000;      // 무선 기본 기상 간격(ms)
constexpr uint8_t MASTER_RADIO_RX_QUEUE_LENGTH = 24;          // 수신 큐 항목 수
constexpr uint8_t MASTER_RADIO_TRACE_LENGTH = 32;             // 통신 추적 보관 건수
static_assert(MASTER_REPLY_WAIT_US > 0 && MASTER_REPLY_WAIT_US < MASTER_CYCLE_BUDGET_US,
              "Reply wait must fit transaction budget");
static_assert(MASTER_CYCLE_BUDGET_US + MASTER_SLAVE_LEAD_US < MASTER_IDLE_PERIOD_US,
              "An idle exchange must fit one slot");
static_assert(MASTER_RECOVERY_GAP_US + MASTER_REPLY_WAIT_US < MASTER_CYCLE_BUDGET_US,
              "Recovery probes must overlap a Slave listening window");
static_assert(MASTER_TRANSPORT_REINIT_US > MASTER_IDLE_PERIOD_US * RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER,
              "Transport recovery must follow normal stale detection");
