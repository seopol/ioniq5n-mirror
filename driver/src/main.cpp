#include <Arduino.h>
#include <driver/gpio.h>

#include "web/ap_ota.h"
#include "communication/can_bus.h"
#include "system/debug_log.h"
#include "mirror_config.h"
#include "storage/mirror_tuning.h"
#include "control/mirror_control.h"
#include "communication/master_radio.h"
#include "sensors/mirror_sensors.h"
#include "system/status_led.h"
#include "calibration/auto_tune.h"

// ============================================================================
// 프로그램 전체 흐름
// ============================================================================
// 1. setup()에서 시리얼과 TWAI(CAN) 드라이버를 시작한다.
// 2. canBusBegin() 내부에서 CAN 수신 태스크와 오류 감시 태스크가 생성된다.
// 3. 수신 태스크는 필요한 CAN 값만 CanRxSnapshot에 계속 갱신한다.
// 4. loop()는 통신 상태 LED만 갱신하고 실시간 처리는 각 전용 태스크가 담당한다.
//
// 이후 미러 제어 기능을 추가하더라도 CAN 수신은 별도 태스크에서 계속 동작한다.

namespace {

// 초기화에 실패한 상태로 나머지 프로그램이 실행되지 않게 정지시키는 함수다.
// 실제 제품 단계에서는 LED 오류 표시나 재부팅 정책을 추가할 수 있다.
[[noreturn]] void haltOnFatalError(const char *message) {
  LOG_LN(message);
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(FATAL_ERROR_DELAY_MS));
  }
}

}  // namespace

void setup() {
  // 이전 재부팅의 HIGH HOLD를 유지한다. CAN 초기화가 끝난 뒤에만 해제하며,
  // 이후 모든 계획된 재부팅에도 같은 TX 보호 종료 핸들러가 적용된다.
  if (!canBusPrepareTxPin()) {
    haltOnFatalError("[FATAL] CAN TX restart protection initialization failed");
  }

  // 통신 초기화 전부터 기본 전원 상태를 빨간색으로 표시한다.
  statusLedBegin();
  // 디버깅 로그가 활성화됐을 때만 USB 시리얼을 초기화한다.
#if USE_DEBUG_LOG
  Serial.begin(DEBUG_SERIAL_BAUD);
  delay(DEBUG_SERIAL_STARTUP_DELAY_MS);
#endif

  LOG_RAW("\n");
  LOG_LN("5N Auto Mirror - TWAI receiver");

  // 타이머와 태스크를 시작하기 전에 한 번만 읽는다. AP에서 저장한 값은 다음 부팅부터 적용한다.
  if (!autoTuneBootBegin(!TEMP_BOOT_DRIVER_AP)) LOG_LN("auto setting request unavailable - AP service required");
  if (!mirrorTuningBegin()) LOG_LN("tuning unavailable - using compiled defaults");

  // 500kbps TWAI 드라이버 설치, 시작, RX/오류감시 태스크 생성을 수행한다.
  if (!canBusBegin()) {
    haltOnFatalError("[FATAL] TWAI initialization failed");
  }

  // 운전석 ADC 평균 측정과 조수석 ESP-NOW 수신을 시작한다.
  if (!mirrorSensorsBegin()) {
    haltOnFatalError("[FATAL] mirror sensor initialization failed");
  }

  // 기어/레버/위치센서를 감시하고 하드웨어 타이머로 CAN 명령을 교대 송신한다.
  // 임시 웹 시험 모드에서는 제어 태스크와 모터 타이머를 시작하지 않는다.
  // 무선 제어권 인계와 AP 시작·종료는 기존 AP 처리 절차를 사용한다.
  if (TEMP_BOOT_DRIVER_AP || autoTuneNeedsServiceAp()) {
    mirrorSensorsSetCommunicationRecoveryEnabled(false);
    if (!apOtaBegin()) {
      haltOnFatalError("[FATAL] AP OTA task initialization failed");
    }
    requestStartApMode();
    return;
  }

  if (!mirrorControlBegin()) {
    haltOnFatalError("[FATAL] mirror controller initialization failed");
  }

  // AP는 여기서 켜지지 않는다. OTA 전용 태스크만 생성되어 notification을
  // 기다리며, P 상태의 미러 스위치 반복 조작이 성립할 때만 AP가 시작된다.
  if (!apOtaBegin()) {
    haltOnFatalError("[FATAL] AP OTA task initialization failed");
  }

  LOG("TWAI %lukbps started",
      static_cast<unsigned long>(CAN_BITRATE_KBPS));
  LOG("TX=GPIO%d, RX=GPIO%d",
      static_cast<int>(CAN_TX_PIN),
      static_cast<int>(CAN_RX_PIN));
}

void loop() {
  // RF 태스크가 게시한 상태만 읽는다. 색이 같으면 실제 LED 출력은 생략한다.
  // LED 전송은 RF/CAN 태스크와 타이머 ISR에서 수행하지 않는다.
  statusLedService(masterRadioIsOnline());
  vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_MS));
}
