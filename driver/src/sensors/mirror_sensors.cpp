#include "mirror_sensors.h"

#include <algorithm>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "../communication/master_radio.h"
#include "../calibration/auto_tune_hooks.h"
#include <esp_timer.h>

namespace {
portMUX_TYPE g_mirrorSensorMux = portMUX_INITIALIZER_UNLOCKED;
MirrorSensorSnapshot g_mirrorSensorState{};
TaskHandle_t g_localSensorTaskHandle = nullptr;
PassengerApRequestStatus g_apStatus = PassengerApRequestStatus::Idle;
uint32_t g_apSequence = 0;

uint16_t sensorPeriodForMode(MirrorSensorMode mode) {
  return mode == MirrorSensorMode::Active ? MIRROR_SENSOR_ACTIVE_PERIOD_MS
                                          : MIRROR_SENSOR_IDLE_PERIOD_MS;
}

uint32_t rightSensorStaleTimeoutForMode(MirrorSensorMode mode) {
  return static_cast<uint32_t>(sensorPeriodForMode(mode)) * RIGHT_SENSOR_STALE_PERIOD_MULTIPLIER;
}

void readLocalSensorsMedian(uint16_t &horizontalMv, uint16_t &verticalMv) {
  uint16_t horizontal[ADC_SAMPLES_PER_UPDATE]{};
  uint16_t vertical[ADC_SAMPLES_PER_UPDATE]{};

  for (uint8_t i = 0; i < ADC_SAMPLES_PER_UPDATE; ++i) {
    horizontal[i] = static_cast<uint16_t>(analogReadMilliVolts(LEFT_HORIZONTAL_SENSOR_PIN));
    vertical[i] = static_cast<uint16_t>(analogReadMilliVolts(LEFT_VERTICAL_SENSOR_PIN));
    delayMicroseconds(ADC_INTER_SAMPLE_DELAY_US);
  }

  // 각 축을 전압 크기순으로 정렬하고 7개 중 4번째 값을 선택한다.
  std::sort(horizontal, horizontal + ADC_SAMPLES_PER_UPDATE);
  std::sort(vertical, vertical + ADC_SAMPLES_PER_UPDATE);
  horizontalMv = horizontal[ADC_SAMPLES_PER_UPDATE / 2U];
  verticalMv = vertical[ADC_SAMPLES_PER_UPDATE / 2U];
}

void localSensorTask(void *parameter) {
  (void)parameter;
  TickType_t nextWakeTime = xTaskGetTickCount();

  for (;;) {
    MirrorSensorMode measurementMode = MirrorSensorMode::Idle;
    portENTER_CRITICAL(&g_mirrorSensorMux);
    measurementMode = g_mirrorSensorState.mode;
    portEXIT_CRITICAL(&g_mirrorSensorMux);

    const uint16_t updatePeriodMs = sensorPeriodForMode(measurementMode);
    uint16_t horizontalMv = 0;
    uint16_t verticalMv = 0;
    const uint32_t measurementStartUs = micros();
    const int64_t autoSampleAtUs = esp_timer_get_time();
    readLocalSensorsMedian(horizontalMv, verticalMv);
    const uint32_t measurementDurationUs = micros() - measurementStartUs;

    const uint32_t nowMs = millis();
    bool autoSampleAccepted = false;
    portENTER_CRITICAL(&g_mirrorSensorMux);
    // 측정 도중 Idle->Active가 바뀌었다면 이 값은 전환 전 샘플이므로 버린다.
    // Active 전환 직후에는 반드시 새 20ms 모드 측정값부터 valid가 올라간다.
    if (g_mirrorSensorState.mode == measurementMode) {
      autoSampleAccepted = measurementMode == MirrorSensorMode::Active;
      g_mirrorSensorState.leftHorizontalPositionSensorMv = horizontalMv;
      g_mirrorSensorState.leftVerticalPositionSensorMv = verticalMv;
      // 실험 단계에서는 전압 범위를 제한하지 않고 측정 완료 여부만 유효 조건으로 사용한다.
      g_mirrorSensorState.leftHorizontalValid = true;
      g_mirrorSensorState.leftVerticalValid = true;
      g_mirrorSensorState.leftLastMs = nowMs;
      g_mirrorSensorState.leftActiveSampleUs = autoSampleAccepted ? autoSampleAtUs : 0;
      g_mirrorSensorState.leftMeasurementDurationUs = measurementDurationUs;
      if (measurementDurationUs > updatePeriodMs * 1000U) {
        g_mirrorSensorState.leftMeasurementOverrunCount++;
      }
      g_mirrorSensorState.leftSampleCount++;
    }
    portEXIT_CRITICAL(&g_mirrorSensorMux);

    // 정상 상태에서는 이전 기준시각에 주기를 더해 측정 시작 간격을 유지한다.
    if (autoSampleAccepted && autoTuneSampleSink())
      autoTuneSampleSink()(true, horizontalMv, verticalMv, autoSampleAtUs);
    // 모드 변경 알림이 오면 남은 500ms 대기를 즉시 끝내고 다음 샘플을 측정한다.
    nextWakeTime += pdMS_TO_TICKS(updatePeriodMs);
    for (;;) {
      const TickType_t nowTicks = xTaskGetTickCount();
      const int32_t remainingTicks = static_cast<int32_t>(nextWakeTime - nowTicks);
      if (remainingTicks <= 0) {
        break;
      }

      if (ulTaskNotifyTake(pdTRUE, static_cast<TickType_t>(remainingTicks)) > 0) {
        nextWakeTime = xTaskGetTickCount();
        break;
      }
    }
  }
}

bool beginEspNowReceiver() {
  if (!WiFi.mode(WIFI_STA))
    return false;
  WiFi.disconnect();
  if (esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK)
    return false;
  if (esp_now_init() != ESP_OK)
    return false;
  esp_err_t result = esp_now_register_recv_cb(masterRadioOnReceive);
  if (result == ESP_OK)
    result = esp_now_register_send_cb(masterRadioOnSent);
  if (result == ESP_OK)
    result = masterRadioConfigureTransport();
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, RIGHT_SENSOR_NODE_MAC, sizeof(RIGHT_SENSOR_NODE_MAC));
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (result == ESP_OK && !esp_now_is_peer_exist(RIGHT_SENSOR_NODE_MAC)) {
    result = esp_now_add_peer(&peer);
  }
  if (result != ESP_OK) {
    esp_now_deinit();
    return false;
  }
  return true;
}
} // namespace

bool mirrorSensorsBegin() {
  if (g_localSensorTaskHandle)
    return true;
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogSetPinAttenuation(LEFT_HORIZONTAL_SENSOR_PIN, ADC_ATTENUATION);
  analogSetPinAttenuation(LEFT_VERTICAL_SENSOR_PIN, ADC_ATTENUATION);
  g_mirrorSensorState.mode = MirrorSensorMode::Idle;
  g_mirrorSensorState.localUpdatePeriodMs = MIRROR_SENSOR_IDLE_PERIOD_MS;
  g_mirrorSensorState.rightRequestedTransmitPeriodMs = MIRROR_SENSOR_IDLE_PERIOD_MS;
  const bool transport = beginEspNowReceiver();
  // 무선 담당 태스크가 초기 통신 실패와 이후 복구를 전담한다.
  if (!masterRadioBegin(transport))
    return false;
  if (xTaskCreatePinnedToCore(localSensorTask, "localMirrorSensors", SENSOR_TASK_STACK, nullptr,
                              SENSOR_TASK_PRIORITY, &g_localSensorTaskHandle,
                              MIRROR_TASK_CORE) != pdPASS)
    return false;
  mirrorSensorsSetMode(MirrorSensorMode::Idle);
  return true;
}

bool mirrorSensorsSetMode(MirrorSensorMode mode) {
  const uint16_t period = sensorPeriodForMode(mode);
  portENTER_CRITICAL(&g_mirrorSensorMux);
  const bool changed = g_mirrorSensorState.mode != mode;
  g_mirrorSensorState.mode = mode;
  g_mirrorSensorState.localUpdatePeriodMs = period;
  g_mirrorSensorState.rightRequestedTransmitPeriodMs = period;
  const uint32_t requestId = ++g_mirrorSensorState.rightCommandSequence;
  g_mirrorSensorState.rightCommandAttemptCount = 0;
  g_mirrorSensorState.rightModeCommandAcknowledged = false;
  g_mirrorSensorState.rightModeCommandFailed = false;
  g_mirrorSensorState.rightCommandAckPeriodMs = 0;
  if (changed && mode == MirrorSensorMode::Active) {
    g_mirrorSensorState.leftHorizontalValid = false;
    g_mirrorSensorState.leftVerticalValid = false;
    g_mirrorSensorState.rightHorizontalValid = false;
    g_mirrorSensorState.rightVerticalValid = false;
  }
  portEXIT_CRITICAL(&g_mirrorSensorMux);
  if (changed && g_localSensorTaskHandle)
    xTaskNotifyGive(g_localSensorTaskHandle);
  const esp_err_t result =
      masterRadioRequest(MirrorSensorCommand::SetTransmitPeriod, period, requestId);
  if (result != ESP_OK)
    mirrorSensorsRadioFailed(MirrorSensorCommand::SetTransmitPeriod, requestId);
  return result == ESP_OK;
}

bool mirrorSensorsRequestPassengerApMode() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  if (g_apStatus != PassengerApRequestStatus::Idle) {
    portEXIT_CRITICAL(&g_mirrorSensorMux);
    return false;
  }
  g_apStatus = PassengerApRequestStatus::Pending;
  const uint32_t requestId = ++g_apSequence;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
  const esp_err_t result = masterRadioRequest(MirrorSensorCommand::EnterApMode, 0, requestId);
  if (result != ESP_OK)
    mirrorSensorsRadioFailed(MirrorSensorCommand::EnterApMode, requestId);
  return result == ESP_OK;
}

PassengerApRequestStatus mirrorSensorsGetPassengerApRequestStatus() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  const PassengerApRequestStatus status = g_apStatus;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
  return status;
}

void mirrorSensorsClearPassengerApRequestStatus() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  g_apStatus = PassengerApRequestStatus::Idle;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsSetCommunicationRecoveryEnabled(bool enabled) {
  masterRadioSetRecoveryEnabled(enabled);
}

// 기존 제어 API를 유지하되 통신을 위한 폴링 작업은 수행하지 않는다.
void mirrorSensorsService() {
}

void mirrorSensorsRadioAttempt(MirrorSensorCommand command, uint32_t requestId, esp_err_t result) {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  if (command == MirrorSensorCommand::SetTransmitPeriod &&
      requestId == g_mirrorSensorState.rightCommandSequence) {
    ++g_mirrorSensorState.rightCommandAttemptCount;
    if (result != ESP_OK)
      ++g_mirrorSensorState.rightCommandSendFailureCount;
  }
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsRadioFailed(MirrorSensorCommand command, uint32_t requestId) {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  if (command == MirrorSensorCommand::SetTransmitPeriod &&
      requestId == g_mirrorSensorState.rightCommandSequence) {
    g_mirrorSensorState.rightModeCommandAcknowledged = false;
    g_mirrorSensorState.rightModeCommandFailed = true;
  } else if (command == MirrorSensorCommand::EnterApMode && requestId == g_apSequence &&
             g_apStatus == PassengerApRequestStatus::Pending) {
    g_apStatus = PassengerApRequestStatus::Failed;
  }
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsRadioApplied(MirrorSensorCommand command, uint32_t requestId, uint16_t period) {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  if (command == MirrorSensorCommand::SetTransmitPeriod &&
      requestId == g_mirrorSensorState.rightCommandSequence &&
      !g_mirrorSensorState.rightModeCommandFailed &&
      period == g_mirrorSensorState.rightRequestedTransmitPeriodMs) {
    g_mirrorSensorState.rightCommandAckSequence = requestId;
    g_mirrorSensorState.rightCommandAckPeriodMs = period;
    ++g_mirrorSensorState.rightCommandAckCount;
    g_mirrorSensorState.rightModeCommandAcknowledged = true;
  } else if (command == MirrorSensorCommand::EnterApMode && requestId == g_apSequence &&
             g_apStatus == PassengerApRequestStatus::Pending) {
    g_apStatus = PassengerApRequestStatus::Acknowledged;
  }
  g_mirrorSensorState.rightLastCommunicationMs = millis();
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsRadioSample(uint16_t horizontal, uint16_t vertical, uint8_t valid,
                              uint32_t sequence, int64_t receivedUs, int64_t activeSampleUs) {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  g_mirrorSensorState.rightHorizontalPositionSensorMv = horizontal;
  g_mirrorSensorState.rightVerticalPositionSensorMv = vertical;
  g_mirrorSensorState.rightHorizontalValid = (valid & MIRROR_SENSOR_HORIZONTAL_VALID) != 0;
  g_mirrorSensorState.rightVerticalValid = (valid & MIRROR_SENSOR_VERTICAL_VALID) != 0;
  g_mirrorSensorState.rightLastMs = static_cast<uint32_t>(receivedUs / 1000);
  g_mirrorSensorState.rightLastCommunicationMs = g_mirrorSensorState.rightLastMs;
  ++g_mirrorSensorState.rightPacketCount;
  g_mirrorSensorState.rightSequence = sequence;
  g_mirrorSensorState.rightActiveSampleUs = activeSampleUs;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsRadioInvalidate() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  g_mirrorSensorState.rightHorizontalValid = false;
  g_mirrorSensorState.rightVerticalValid = false;
  g_mirrorSensorState.rightModeCommandAcknowledged = false;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

void mirrorSensorsRadioRejected() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  ++g_mirrorSensorState.rejectedEspNowPacketCount;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
}

bool mirrorSensorsRadioReinitialize() {
  esp_now_deinit();
  portENTER_CRITICAL(&g_mirrorSensorMux);
  ++g_mirrorSensorState.espNowReinitializationCount;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
  return beginEspNowReceiver();
}

MirrorSensorSnapshot mirrorSensorsGetSnapshot() {
  portENTER_CRITICAL(&g_mirrorSensorMux);
  MirrorSensorSnapshot snapshot = g_mirrorSensorState;
  portEXIT_CRITICAL(&g_mirrorSensorMux);
  const uint32_t now = millis();
  if (now - snapshot.leftLastMs > rightSensorStaleTimeoutForMode(snapshot.mode)) {
    snapshot.leftHorizontalValid = snapshot.leftVerticalValid = false;
  }
  const uint32_t rightTimeoutMs = autoTuneControlService()
                                      ? AUTO_TUNE_RIGHT_MAX_AGE_US / 1000
                                      : rightSensorStaleTimeoutForMode(snapshot.mode);
  if ((snapshot.rightHorizontalValid || snapshot.rightVerticalValid) &&
      millis() - snapshot.rightLastMs > rightTimeoutMs) {
    snapshot.rightHorizontalValid = false;
    snapshot.rightVerticalValid = false;
  }
  return snapshot;
}
