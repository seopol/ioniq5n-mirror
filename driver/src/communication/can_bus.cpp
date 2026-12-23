#include "can_bus.h"
#include "../system/debug_log.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>

// ============================================================================
// CAN 모듈 동작 흐름
// ============================================================================
// canBusBegin()
//   ├─ TWAI 드라이버 설치 (500kbps, 듀얼 필터, Normal 모드)
//   ├─ canRxTask/canAlertTask 생성 (시작 알림 대기)
//   └─ TWAI 시작 및 TX HOLD 해제 후 두 태스크 실행
//
// 두 태스크는 FreeRTOS에서 독립적으로 대기하므로 loop()를 막지 않는다.

namespace {

// ============================================================================
// 태스크 설정과 내부 공유 상태
// ============================================================================
// CAN 상태는 RX 태스크가 쓰고 loop()/제어 태스크가 읽는다.
// ESP32-S3의 서로 다른 코어가 동시에 접근할 수 있으므로 portMUX로 보호한다.
portMUX_TYPE g_canStateMux = portMUX_INITIALIZER_UNLOCKED;

// g_canState는 이 파일 안에서만 직접 수정한다.
// 외부에서는 canBusGetSnapshot()으로 복사본을 받아야 한다.
CanRxSnapshot g_canState{};

// 중복 태스크 생성을 막고 향후 종료/재시작 기능에 사용하기 위한 핸들이다.
TaskHandle_t g_canRxTaskHandle = nullptr;
TaskHandle_t g_canAlertTaskHandle = nullptr;

portMUX_TYPE g_canLifecycleMux = portMUX_INITIALIZER_UNLOCKED;
bool g_restartRequested = false;
bool g_txProtectionReady = false;
bool g_driverInstalled = false;
bool g_canReady = false;
uint32_t g_activeCanOperations = 0;
constexpr uint32_t CAN_RESTART_DRAIN_TIMEOUT_MS = 50;

void setDriverInstalled(bool installed) {
  portENTER_CRITICAL(&g_canLifecycleMux);
  g_driverInstalled = installed;
  portEXIT_CRITICAL(&g_canLifecycleMux);
}

bool restartRequested() {
  portENTER_CRITICAL(&g_canLifecycleMux);
  const bool requested = g_restartRequested;
  portEXIT_CRITICAL(&g_canLifecycleMux);
  return requested;
}

// TX 제출, 완료 확인, 경보 처리 중 상태 변경에만 사용 권한을 부여한다.
// 큐에서 대기 중인 수신 작업이 계획된 재부팅을 지연시키지 않도록 한다.
class CanOperation {
public:
  CanOperation() {
    portENTER_CRITICAL(&g_canLifecycleMux);
    acquired_ = !g_restartRequested;
    if (acquired_)
      ++g_activeCanOperations;
    portEXIT_CRITICAL(&g_canLifecycleMux);
  }

  ~CanOperation() {
    if (!acquired_)
      return;
    portENTER_CRITICAL(&g_canLifecycleMux);
    --g_activeCanOperations;
    portEXIT_CRITICAL(&g_canLifecycleMux);
  }

  explicit operator bool() const {
    return acquired_;
  }

  CanOperation(const CanOperation &) = delete;
  CanOperation &operator=(const CanOperation &) = delete;

private:
  bool acquired_ = false;
};

void parkDuringRestart() {
  while (restartRequested())
    vTaskSuspend(nullptr);
}

bool holdCanTxHigh() {
  // 핀을 일반 GPIO 출력에 다시 연결하기 전에 출력 래치를 설정한다.
  // 핀이 TWAI에 연결된 상태에서는 gpio_set_level만으로 출력을 바꿀 수 없다.
  const esp_err_t level = gpio_set_level(CAN_TX_PIN, 1);
  const esp_err_t direction = gpio_set_direction(CAN_TX_PIN, GPIO_MODE_OUTPUT);
  const esp_err_t held = gpio_hold_en(CAN_TX_PIN);
  return level == ESP_OK && direction == ESP_OK && held == ESP_OK;
}

// ============================================================================
// TWAI 하드웨어 듀얼 필터 생성
// ============================================================================
// ESP32-S3 TWAI의 듀얼 필터 모드는 32비트 필터 공간을 16비트씩 나눈다.
//
// 첫 번째 필터 : EXT 0x00C03504의 ID[28:13] 비교
// 두 번째 필터 : STD 0x401의 11비트 ID 비교
//
// 확장 ID는 29비트 전체를 한 슬롯에서 비교할 수 없다. 같은 상위 16비트를
// 가진 다른 확장 프레임도 하드웨어 필터를 통과할 수 있으므로, canRxTask에서
// 0x00C03504 전체 ID를 한 번 더 검사한다.
//
// Acceptance Mask 비트 의미:
//   0 = 해당 비트를 반드시 비교
//   1 = 해당 비트를 무시
twai_filter_config_t makeMirrorGearDualFilter() {
  // 확장 ID의 상위 16비트(ID bit 28~13)를 첫 번째 필터에 배치한다.
  constexpr uint16_t gearUpper16 = static_cast<uint16_t>((CAN_ID_GEAR_EXT >> 13) & 0xFFFFU);

  constexpr uint8_t acr0 = static_cast<uint8_t>(gearUpper16 >> 8);
  constexpr uint8_t acr1 = static_cast<uint8_t>(gearUpper16 & 0xFFU);
  constexpr uint8_t acr2 = static_cast<uint8_t>(CAN_ID_MIRROR_STD >> 3);
  constexpr uint8_t acr3 = static_cast<uint8_t>((CAN_ID_MIRROR_STD & 0x07U) << 5);

  // 표준 ID는 11비트를 ACR2와 ACR3의 상위 3비트에 나누어 배치한다.
  twai_filter_config_t filter{};
  filter.single_filter = false;
  filter.acceptance_code = (static_cast<uint32_t>(acr0) << 24) |
                           (static_cast<uint32_t>(acr1) << 16) |
                           (static_cast<uint32_t>(acr2) << 8) | static_cast<uint32_t>(acr3);
  // 마지막 5비트는 표준 ID가 아닌 RTR 등 제어 비트이므로 비교하지 않는다.
  filter.acceptance_mask = 0x0000001FU;
  return filter;
}

// ============================================================================
// CAN 수신 태스크
// ============================================================================
// twai_receive(portMAX_DELAY)는 프레임이 없을 때 CPU를 소비하며 반복하지 않고
// 대기 상태로 들어간다. 프레임이 도착하면 깨어나 형식/ID/DLC를 검사한다.
void canRxTask(void *parameter) {
  (void)parameter;
  // 시작에 성공할 때까지 이 태스크는 드라이버 큐 대신 자체 알림을 기다린다.
  // 초기화에 실패하면 이 상태에서 태스크를 안전하게 삭제할 수 있다.
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  twai_message_t message{};

  for (;;) {
    parkDuringRestart();
    // Remote Frame(RTR)은 데이터 바이트가 없으므로 저장 대상에서 제외한다.
    if (twai_receive(&message, portMAX_DELAY) != ESP_OK || message.rtr) {
      continue;
    }
    if (restartRequested())
      continue;

    const uint32_t nowMs = millis();

    // ------------------------------------------------------------------------
    // 표준 ID 0x401: 네 번째 바이트(data[3])만 미러 상태로 저장
    // ------------------------------------------------------------------------
    if (!message.extd && message.identifier == CAN_ID_MIRROR_STD && message.data_length_code >= 4) {
      // 값, 시각, 횟수, valid가 서로 다른 시점으로 보이지 않게 한 번에 갱신한다.
      portENTER_CRITICAL(&g_canStateMux);
      g_canState.mirrorState = message.data[3];
      g_canState.mirrorLastMs = nowMs;
      g_canState.mirrorRxCount++;
      g_canState.mirrorValid = true;

      // 0x401에는 레버 상태뿐 아니라 미러 구동 명령도 들어온다.
      // 자동화 활성 상태가 구동 명령(0x09 등)에 덮어써지지 않도록
      // 확인된 레버 위치 0x01/0x02/0x03만 별도 상태로 저장한다.
      if (message.data[3] == MIRROR_SWITCH_DRIVER_AUTO ||
          message.data[3] == MIRROR_SWITCH_NEUTRAL || message.data[3] == MIRROR_SWITCH_PASSENGER) {
        g_canState.mirrorSwitchState = message.data[3];
        g_canState.mirrorSwitchLastMs = nowMs;
        g_canState.mirrorSwitchRxCount++;
        g_canState.mirrorSwitchValid = true;
      }
      portEXIT_CRITICAL(&g_canStateMux);
      continue;
    }

    // ------------------------------------------------------------------------
    // 확장 ID 0x00C03504: 첫 번째 바이트(data[0])만 기어 상태로 저장
    // ------------------------------------------------------------------------
    if (message.extd && message.identifier == CAN_ID_GEAR_EXT && message.data_length_code >= 1) {
      portENTER_CRITICAL(&g_canStateMux);
      g_canState.gearState = message.data[0];
      g_canState.gearLastMs = nowMs;
      g_canState.gearRxCount++;
      g_canState.gearValid = true;
      portEXIT_CRITICAL(&g_canStateMux);
    }
  }
}

// ============================================================================
// TWAI 오류/상태 경보 태스크
// ============================================================================
// BUS-OFF 복구 순서:
//   1. 송신 오류 누적으로 TWAI_ALERT_BUS_OFF 발생
//   2. twai_initiate_recovery()로 CAN 규격상의 버스 복구 절차 시작
//   3. 복구 완료 후 TWAI_ALERT_BUS_RECOVERED 발생
//   4. 복구 직후 컨트롤러는 STOPPED 상태이므로 twai_start()로 다시 시작
//
// twai_read_alerts(portMAX_DELAY) 역시 경보가 없을 때 CPU를 사용하지 않고 대기한다.
void publishRecoveryResult(esp_err_t result) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_canStateMux);
  auto &bus = g_canState.recovery;
  bus.finishedEpoch = bus.epoch;
  bus.finishedMs = now;
  bus.result = result;
  bus.offline = result != ESP_OK;
  portEXIT_CRITICAL(&g_canStateMux);
}

void canAlertTask(void *parameter) {
  (void)parameter;
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  for (;;) {
    parkDuringRestart();
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, portMAX_DELAY) != ESP_OK) {
      continue;
    }
    CanOperation operation;
    if (!operation)
      continue;

    if (alerts & TWAI_ALERT_BUS_OFF) {
      twai_status_info_t status{};
      const bool valid = twai_get_status_info(&status) == ESP_OK;
      const uint32_t now = millis();
      portENTER_CRITICAL(&g_canStateMux);
      auto &bus = g_canState.recovery;
      ++bus.epoch;
      bus.startedMs = now;
      bus.offline = true;
      bus.txErrors = valid ? status.tx_error_counter : UINT16_MAX;
      bus.rxErrors = valid ? status.rx_error_counter : UINT16_MAX;
      bus.txFailures = status.tx_failed_count;
      portEXIT_CRITICAL(&g_canStateMux);
      LOG_LN("BUS_OFF - recovery started");
      const esp_err_t result = twai_initiate_recovery();
      if (result != ESP_OK) {
        publishRecoveryResult(result);
        LOG("recovery request failed: %d", result);
      }
    }

    if (alerts & TWAI_ALERT_BUS_RECOVERED) {
      LOG_LN("bus recovered - restarting controller");
      const esp_err_t result = twai_start();
      publishRecoveryResult(result);
      if (result != ESP_OK) {
        LOG("restart failed: %d", result);
      }
    }

    if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
      // 수신 태스크가 처리하는 속도보다 프레임 유입이 빠르면 일부 프레임이 유실된다.
      LOG_LN("RX queue full - frame dropped");
    }

    if (alerts & TWAI_ALERT_TX_FAILED) {
      LOG_LN("TX failed");
    }
  }
}

} // namespace

bool canBusPrepareTxPin() {
  if (g_txProtectionReady)
    return !restartRequested();
  if (!holdCanTxHigh())
    return false;
  if (esp_register_shutdown_handler(canBusPrepareForRestart) != ESP_OK)
    return false;
  g_txProtectionReady = true;
  return true;
}

void canBusPrepareForRestart() {
  portENTER_CRITICAL(&g_canLifecycleMux);
  if (g_restartRequested) {
    portEXIT_CRITICAL(&g_canLifecycleMux);
    return;
  }
  g_restartRequested = true;
  const bool installed = g_driverInstalled;
  portEXIT_CRITICAL(&g_canLifecycleMux);

  // esp_restart는 스케줄러를 정지하기 전에 핸들러를 호출한다. 이미 승인한 작업은
  // 어느 CPU 코어에서든 정상 CAN 송신을 중단하지 않고 완료할 수 있으며,
  // 이후의 호출은 진입 단계에서 차단한다.
  // 호출자가 긴 송신 큐 대기 시간을 지정했더라도 여기서는 대기 시간을 제한한다.
  const uint32_t started = millis();
  for (;;) {
    portENTER_CRITICAL(&g_canLifecycleMux);
    const bool drained = g_activeCanOperations == 0;
    portEXIT_CRITICAL(&g_canLifecycleMux);
    if (drained || millis() - started >= CAN_RESTART_DRAIN_TIMEOUT_MS)
      break;
    vTaskDelay(1);
  }

  // twai_stop은 RX/TX 큐와 경보 세마포어를 유지한다. BUS_OFF 또는
  // RECOVERING 상태에서 호출이 거부돼도 TX 연결을 해제하고 HOLD를 걸어
  // 실제 핀을 보호한다. 여기서 드라이버를 제거하거나 대기 중인 태스크를 삭제하지 않는다.
  if (installed)
    (void)twai_stop();
  (void)holdCanTxHigh();
}

// ============================================================================
// TWAI 초기화 및 백그라운드 태스크 생성
// ============================================================================
bool canBusBegin() {
  // 이미 시작된 상태에서 다시 호출되면 드라이버와 태스크를 중복 생성하지 않는다.
  if (restartRequested())
    return false;
  if (g_canReady) {
    return true;
  }
  if (!canBusPrepareTxPin())
    return false;

  // 이번 단계에서 실제로 처리할 경보만 활성화한다.
  constexpr uint32_t alerts = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                              TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_TX_FAILED;

  // Normal 모드는 수신과 송신이 모두 가능하며 정상 CAN 노드처럼 ACK를 보낸다.
  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  general.rx_queue_len = CAN_RX_QUEUE_LENGTH;
  // 프레임이 밀렸을 때 여러 개가 누적되어 뒤늦게 몰아서 나가지 않도록 1개로 제한한다.
  general.tx_queue_len = CAN_TX_QUEUE_LENGTH;
  general.alerts_enabled = alerts;

  // 차량 버스 속도 500kbps와 위에서 만든 듀얼 필터를 적용한다.
  const twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  const twai_filter_config_t filter = makeMirrorGearDualFilter();

  // 1단계: TWAI 드라이버가 사용할 GPIO, 큐, 비트 타이밍, 필터를 설치한다.
  esp_err_t result = twai_driver_install(&general, &timing, &filter);
  if (result != ESP_OK) {
    LOG("driver install failed: %d", result);
    return false;
  }
  setDriverInstalled(true);

  // 2단계: 두 태스크를 생성하되, 아직 드라이버의 큐/세마포어에는 진입시키지 않는다.
  BaseType_t taskResult =
      xTaskCreatePinnedToCore(canRxTask, "canRx", CAN_RX_TASK_STACK, nullptr, CAN_RX_TASK_PRIORITY,
                              &g_canRxTaskHandle, MIRROR_TASK_CORE);

  if (taskResult != pdPASS) {
    LOG_LN("RX task creation failed");
    twai_driver_uninstall();
    setDriverInstalled(false);
    holdCanTxHigh();
    g_canRxTaskHandle = nullptr;
    return false;
  }

  // BUS-OFF 등 TWAI 경보 전담 태스크도 같은 코어에 생성한다.
  taskResult =
      xTaskCreatePinnedToCore(canAlertTask, "canAlert", CAN_ALERT_TASK_STACK, nullptr,
                              CAN_ALERT_TASK_PRIORITY, &g_canAlertTaskHandle, MIRROR_TASK_CORE);

  if (taskResult != pdPASS) {
    LOG_LN("alert task creation failed");
    vTaskDelete(g_canRxTaskHandle);
    g_canRxTaskHandle = nullptr;
    twai_driver_uninstall();
    setDriverInstalled(false);
    holdCanTxHigh();
    g_canAlertTaskHandle = nullptr;
    return false;
  }

  // 두 태스크 모두 알림을 기다리는 상태이다. GPIO 매트릭스 연결, 주변장치 초기화와
  // 설정, 컨트롤러 시작이 끝날 때까지 핀의 HOLD를 유지한다.
  result = twai_start();
  if (result == ESP_OK)
    result = gpio_hold_dis(CAN_TX_PIN);
  if (result != ESP_OK) {
    LOG("CAN start/TX handoff failed: %d", result);
    (void)twai_stop();
    vTaskDelete(g_canRxTaskHandle);
    vTaskDelete(g_canAlertTaskHandle);
    g_canRxTaskHandle = g_canAlertTaskHandle = nullptr;
    twai_driver_uninstall();
    setDriverInstalled(false);
    holdCanTxHigh();
    return false;
  }

  g_canReady = true;
  xTaskNotifyGive(g_canRxTaskHandle);
  xTaskNotifyGive(g_canAlertTaskHandle);
  return true;
}

// ============================================================================
// 공유 CAN 상태 읽기
// ============================================================================
CanRxSnapshot canBusGetSnapshot() {
  CanRxSnapshot snapshot{};
  // 크리티컬 섹션은 구조체를 복사하는 짧은 동안만 유지한다.
  portENTER_CRITICAL(&g_canStateMux);
  snapshot = g_canState;
  portEXIT_CRITICAL(&g_canStateMux);
  return snapshot;
}

// ============================================================================
// 공통 CAN 송신 함수
// ============================================================================
// 모든 미러 송신은 이 함수를 통해 재부팅 및 BUS-OFF/복구 중 차단된다.
bool canBusReadyForRetry() {
  CanOperation operation;
  twai_status_info_t status{};
  return operation && twai_get_status_info(&status) == ESP_OK &&
         status.state == TWAI_STATE_RUNNING && status.msgs_to_tx == 0;
}

esp_err_t canBusTransmit(const twai_message_t &message, TickType_t waitTicks) {
  CanOperation operation;
  if (!operation)
    return ESP_ERR_INVALID_STATE;
  // RUNNING 이외의 STOPPED/BUS_OFF/RECOVERING 상태에서는 송신하지 않는다.
  twai_status_info_t status{};
  const esp_err_t statusResult = twai_get_status_info(&status);
  if (statusResult != ESP_OK) {
    return statusResult;
  }

  if (status.state != TWAI_STATE_RUNNING) {
    return ESP_ERR_INVALID_STATE;
  }

  // 주기 제어 프레임은 이전 프레임이 남아 있으면 이번 슬롯을 버린다.
  // 기다렸다가 전송하면 일정한 간격이 무너지고 프레임이 몰릴 수 있다.
  if (waitTicks == 0 && status.msgs_to_tx > 0) {
    return ESP_ERR_TIMEOUT;
  }

  const uint32_t failuresBefore = status.tx_failed_count;
  const esp_err_t submitted = twai_transmit(&message, waitTicks);
  if (submitted != ESP_OK)
    return submitted;
  // 미러 TX 태스크만 프레임을 제출한다. 하드웨어가 송신 실패를 보고하지 않고
  // 해당 프레임을 해제한 뒤에만 송신 횟수에 포함한다.
  const uint32_t started = millis();
  do {
    if (twai_get_status_info(&status) != ESP_OK || status.state != TWAI_STATE_RUNNING ||
        status.tx_failed_count != failuresBefore)
      return ESP_FAIL;
    if (status.msgs_to_tx == 0)
      return ESP_OK;
    vTaskDelay(1);
  } while (millis() - started < MIRROR_SENSOR_ACTIVE_PERIOD_MS);
  return ESP_ERR_TIMEOUT;
}
