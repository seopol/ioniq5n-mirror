#include <Arduino.h>
#include <esp_system.h>

#include "ap_ota.h"
#include "debug_log.h"
#include "lin_power.h"
#include "passenger_mirror_sensors.h"
#include "status_led.h"
#include "slave_radio.h"

// ============================================================================
// 보조석 미러 위치센서 송신 보드 진입점
// ============================================================================
// 실제 센서 측정, 주기 변경 명령 처리, ESP-NOW 송신은 별도 태스크에서 수행한다.
// loop()는 제어 타이밍에 관여하지 않으며 상태 LED와 디버그 입력을 처리한다.

namespace {
[[noreturn]] void restartAfterInitializationFailure(const char *message) {
  LOG_LN(message);
  (void)message;
  // 초기화 실패 재부팅이 LIN의 5초 무활동 판단을 계속 초기화하지 않게 합니다.
  linPowerWaitBeforeRestart();
  // 재부팅하면 초기화 도중 생성된 태스크와 타이머, Wi-Fi 자원이 모두 정리된다.
  // 재시도 전에 다른 태스크에 실행 시간을 양보한다. 무선 감시 태스크 없이 loop()에 진입하지 않는다.
  vTaskDelay(pdMS_TO_TICKS(1000));
  esp_restart();
}
}

void setup() {
  // INH로 복귀한 전원을 유지하고, 기존 기능보다 먼저 LIN 감시를 시작합니다.
  if (!linPowerBegin()) {
    restartAfterInitializationFailure("passenger LIN power initialization failed");
  }

  // 통신 초기화 전부터 기본 전원 상태를 빨간색으로 표시한다.
  statusLedBegin();
  Serial.begin(115200);
  delay(300);

  // 실제 AP는 시작하지 않고 OTA 태스크만 알림 대기 상태로 준비한다.
  // 센서 명령 수신을 시작하기 전에 준비하여 빠른 AP 명령도 놓치지 않는다.
  if (!apOtaBegin()) {
    restartAfterInitializationFailure("passenger AP OTA task initialization failed");
  }

  if (!passengerMirrorSensorsBegin()) {
    restartAfterInitializationFailure("passenger mirror sensor initialization failed");
  }

  LOG_LN("passenger mirror sensor board ready");
}

void loop() {
  // RF 태스크의 게시 상태만 읽고 색이 달라질 때만 LED를 출력한다.
  statusLedService(slave_radio::isOnline());
  static char line[64]{};
  static size_t used = 0;
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[used] = '\0';
      if (used) slave_radio::handleCommand(line);
      used = 0;
    } else if (used + 1 < sizeof(line)) line[used++] = ch;
    else used = 0;
  }
#if USE_DEBUG_LOG
  static uint32_t lastLogMs = 0;
  const uint32_t nowMs = millis();

  if (nowMs - lastLogMs >= 1000U) {
    lastLogMs = nowMs;
    const PassengerMirrorSensorSnapshot sensor =
        passengerMirrorSensorsGetSnapshot();

    LOG("H=%umV V=%umV period=%ums master=%u seq=%lu sent=%lu fail=%lu "
        "cmd=%lu ack=%lu watchdog=%u recovery=%u reinit=%lu last=%lu",
        sensor.horizontalMv,
        sensor.verticalMv,
        sensor.transmitPeriodMs,
        sensor.masterKnown ? 1U : 0U,
        static_cast<unsigned long>(sensor.sensorSequence),
        static_cast<unsigned long>(sensor.sentPacketCount),
        static_cast<unsigned long>(sensor.sendFailureCount),
        static_cast<unsigned long>(sensor.receivedCommandCount),
        static_cast<unsigned long>(sensor.sentAckCount),
        sensor.communicationWatchdogArmed ? 1U : 0U,
        sensor.waitingAfterEspNowReinit ? 1U : 0U,
        static_cast<unsigned long>(sensor.espNowReinitCount),
        static_cast<unsigned long>(sensor.lastMasterCommunicationMs));
  }
#endif

  delay(100);
}
