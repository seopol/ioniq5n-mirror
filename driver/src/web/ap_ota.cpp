#include "ap_ota.h"

#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>
#include <nvs_flash.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "../system/debug_log.h"
#include "../mirror_config.h"
#include "../communication/master_radio.h"
#include "../communication/master_radio_config.h"
#include "../system/status_led.h"
#include "ap_web.h"

namespace {

enum class ApMode : uint32_t { Settings = 1, Recovery };

const char RECOVERY_PAGE[] PROGMEM = R"html(<!doctype html>
<html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>5N 미러 펌웨어 복구</title>
<h1>5N 미러 펌웨어 복구</h1>
<form action="/update" method="post" enctype="multipart/form-data">
<p><label>펌웨어 파일 (.bin) <input type="file" name="firmware" accept=".bin" required></label></p>
<button type="submit">업로드</button>
</form>
<p>업로드가 완료되면 자동으로 재부팅합니다. 업로드하지 않으면 5분 후 재부팅합니다.</p>
</html>)html";

WebServer g_apOtaServer(AP_OTA_SERVER_PORT);
TaskHandle_t g_apModeTaskHandle = nullptr;
volatile bool g_apModeActive = false;
bool g_routesConfigured = false;
ApMode g_apMode = ApMode::Settings;

uint32_t g_lastFirmwareBytes = 0;
bool g_lastFirmwareOk = false;
bool g_updateSessionStarted = false;
bool g_updateWriteFailed = false;
uint32_t g_apStartedMs = 0;
char g_nvsResetToken[9]{};
uint32_t g_nvsResetTokenMs = 0;
constexpr uint32_t NVS_RESET_CONFIRM_MS = 60000;

uint32_t apAutoRestartRemainingSeconds() {
  const uint32_t elapsedMs = millis() - g_apStartedMs;
  if (elapsedMs >= AP_OTA_AUTO_RESTART_TIMEOUT_MS) {
    return 0;
  }
  return (AP_OTA_AUTO_RESTART_TIMEOUT_MS - elapsedMs + 999U) / 1000U;
}

void handleFirmwareUpload() {
  HTTPUpload &upload = g_apOtaServer.upload();

  if (upload.status == UPLOAD_FILE_START) {
    // 사용자가 파일 전송을 시작했으므로 업로드 실패 시에도 다시 시도할 시간을 준다.
    g_apStartedMs = millis();
    g_lastFirmwareBytes = 0;
    g_lastFirmwareOk = false;
    g_updateWriteFailed = false;
    g_updateSessionStarted = Update.begin(UPDATE_SIZE_UNKNOWN);
    if (!g_updateSessionStarted) {
      g_updateWriteFailed = true;
      LOG("OTA Update.begin failed: error=%u", Update.getError());
    } else {
      LOG("OTA upload started: %s", upload.filename.c_str());
    }
    return;
  }

  if (upload.status == UPLOAD_FILE_WRITE) {
    g_lastFirmwareBytes += upload.currentSize;
    if (!g_updateSessionStarted || g_updateWriteFailed) {
      return;
    }

    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      g_updateWriteFailed = true;
      LOG("OTA Update.write failed: error=%u", Update.getError());
    }
    return;
  }

  if (upload.status == UPLOAD_FILE_END) {
    if (g_updateSessionStarted && !g_updateWriteFailed && g_lastFirmwareBytes > 0 &&
        Update.end(true)) {
      g_lastFirmwareOk = true;
      LOG("OTA upload completed: %lu bytes", static_cast<unsigned long>(g_lastFirmwareBytes));
    } else {
      g_lastFirmwareOk = false;
      if (g_updateSessionStarted) {
        Update.abort();
      }
      LOG("OTA upload finalization failed: error=%u", Update.getError());
      g_apStartedMs = millis();
    }
    g_updateSessionStarted = false;
    return;
  }

  if (upload.status == UPLOAD_FILE_ABORTED) {
    if (g_updateSessionStarted) {
      Update.abort();
    }
    g_updateSessionStarted = false;
    g_updateWriteFailed = true;
    g_lastFirmwareOk = false;
    g_apStartedMs = millis();
    LOG_LN("OTA upload aborted by client");
  }
}

void handleFirmwareUpdate() {
  const bool ok = g_lastFirmwareOk && g_lastFirmwareBytes > 0 && !Update.hasError();
  if (g_apMode == ApMode::Recovery) {
    g_apOtaServer.send_P(
        ok ? 200 : 400, PSTR("text/html; charset=utf-8"),
        ok ? PSTR("<meta charset=utf-8><p>업로드 완료. 재부팅합니다.</p>")
           : PSTR("<meta charset=utf-8><p>업로드 실패. <a href='/'>다시 시도</a></p>"));
  } else {
    mirrorWebSendUpdateResult(g_apOtaServer, ok, g_lastFirmwareBytes);
  }

  if (!ok) {
    Update.abort();
    return;
  }

  vTaskDelay(pdMS_TO_TICKS(AP_OTA_RESTART_DELAY_MS));
  ESP.restart();
}

void handleManualRestart() {
  mirrorWebSendRestart(g_apOtaServer);

  LOG_LN("manual restart requested from AP web page");
#if USE_DEBUG_LOG
  Serial.flush();
#endif
  vTaskDelay(pdMS_TO_TICKS(AP_OTA_RESTART_DELAY_MS));
  ESP.restart();
}

void handleNvsResetConfirm() {
  snprintf(g_nvsResetToken, sizeof(g_nvsResetToken), "%08lx",
           static_cast<unsigned long>(esp_random()));
  g_nvsResetTokenMs = millis();
  char page[850];
  snprintf(page, sizeof(page),
           "<!doctype html><html lang='ko'><meta charset='utf-8'>"
           "<meta name='viewport' content='width=device-width, initial-scale=1'>"
           "<title>운전석 설정 초기화</title><h1>운전석 설정 초기화</h1>"
           "<p>저장 위치, 수동 조정값, 학습값, 시험 예약과 결과를 모두 삭제합니다. "
           "설치된 펌웨어는 유지됩니다.</p>"
           "<form method='post' action='/nvs-reset'>"
           "<input type='hidden' name='token' value='%s'>"
           "<p><label><input type='checkbox' name='confirm' value='1' required> "
           "저장된 설정을 모두 지우는 데 동의합니다.</label></p>"
           "<button type='submit'>설정 삭제 및 재부팅</button></form>"
           "<p><a href='/'>취소</a></p></html>",
           g_nvsResetToken);
  g_apOtaServer.sendHeader("Cache-Control", "no-store");
  g_apOtaServer.send(200, "text/html; charset=utf-8", page);
}

void handleNvsReset() {
  if (!g_nvsResetToken[0] || millis() - g_nvsResetTokenMs >= NVS_RESET_CONFIRM_MS ||
      g_apOtaServer.arg("token") != g_nvsResetToken || g_apOtaServer.arg("confirm") != "1") {
    g_apOtaServer.send_P(
        403, PSTR("text/html; charset=utf-8"),
        PSTR(
            "<meta charset=utf-8><p><a href='/nvs-reset'>초기화 확인 화면을 다시 열어 주세요.</a></p>"));
    return;
  }
  g_nvsResetToken[0] = '\0';
  g_apOtaServer.sendHeader("Cache-Control", "no-store");
  g_apOtaServer.sendHeader("Connection", "close");
  g_apOtaServer.send_P(
      202, PSTR("text/html; charset=utf-8"),
      PSTR(
          "<meta charset=utf-8><p>초기화 요청을 받았습니다. Wi-Fi 연결이 끊어지고 보드가 재부팅합니다.</p>"));
  vTaskDelay(pdMS_TO_TICKS(AP_OTA_RESTART_DELAY_MS));
  WiFi.mode(WIFI_OFF);
  const esp_err_t result = nvs_flash_erase();
  if (result != ESP_OK) {
    LOG("NVS erase failed: %s", esp_err_to_name(result));
  }
  ESP.restart();
}

void configureRoutes(ApMode mode) {
  if (g_routesConfigured) {
    return;
  }

  g_apOtaServer.on("/update", HTTP_POST, handleFirmwareUpdate, handleFirmwareUpload);
  if (mode == ApMode::Recovery) {
    g_apOtaServer.on("/", HTTP_GET, []() {
      g_apOtaServer.send_P(200, PSTR("text/html; charset=utf-8"), RECOVERY_PAGE);
    });
    g_apOtaServer.onNotFound([]() {
      g_apOtaServer.send_P(404, PSTR("text/plain"), PSTR("Not found"));
    });
    g_routesConfigured = true;
    return;
  }

  g_apOtaServer.on("/", HTTP_GET, []() {
    mirrorWebSendRoot(g_apOtaServer, apAutoRestartRemainingSeconds());
  });
  g_apOtaServer.on("/restart", HTTP_POST, handleManualRestart);
  g_apOtaServer.on("/nvs-reset", HTTP_GET, handleNvsResetConfirm);
  g_apOtaServer.on("/nvs-reset", HTTP_POST, handleNvsReset);
  g_apOtaServer.on("/learning", HTTP_POST, []() {
    mirrorWebSaveLearning(g_apOtaServer);
  });
  g_apOtaServer.on("/learning/criteria", HTTP_POST, []() {
    mirrorLearningCriteriaWebSave(g_apOtaServer);
  });
  g_apOtaServer.on("/auto-tune", HTTP_POST, []() {
    autoTuneWebSave(g_apOtaServer);
  });
  g_apOtaServer.on("/operation-events", HTTP_GET, []() {
    mirrorWebSendFaultLog(g_apOtaServer);
  });
  g_apOtaServer.on("/auto-tune/details", HTTP_GET, []() {
    autoTuneWebSendDetails(g_apOtaServer);
  });
  g_apOtaServer.on("/tuning", HTTP_POST, []() {
    mirrorTuningWebSave(g_apOtaServer);
  });
  g_apOtaServer.on("/tuning/defaults", HTTP_POST, []() {
    mirrorWebRestoreDefaults(g_apOtaServer);
  });
  g_apOtaServer.on("/learning/reset", HTTP_POST, []() {
    mirrorWebResetLearning(g_apOtaServer);
  });
  g_apOtaServer.on("/positions/reset", HTTP_POST, []() {
    mirrorWebResetPositions(g_apOtaServer);
  });
  g_apOtaServer.onNotFound([]() {
    g_apOtaServer.sendHeader("Location", "/", true);
    g_apOtaServer.send(302, "text/plain", "");
  });
  g_routesConfigured = true;
}

bool startApMode() {
  if (g_apModeActive) {
    return true;
  }

  // RF 소유 태스크가 송신 정리·ESP-NOW 중단을 마친 뒤에만 AP를 시작한다.
  if (!masterRadioPrepareLocalAp(MASTER_LOCAL_AP_PREPARE_TIMEOUT_MS)) {
    LOG_LN("AP OTA radio handoff failed");
    return false;
  }
  // AP 동안에는 RF 소유 태스크가 Wi-Fi 모드나 ESP-NOW를 재설정하지 않는다.
  if (!WiFi.mode(WIFI_AP_STA)) {
    LOG_LN("AP OTA Wi-Fi AP+STA mode setup failed");
    return false;
  }

  const char *ssid = g_apMode == ApMode::Recovery ? AP_RECOVERY_SSID : AP_OTA_SSID;
  if (!WiFi.softAP(ssid, AP_OTA_PASSWORD, ESPNOW_CHANNEL, 0, AP_OTA_MAX_CONNECTIONS)) {
    LOG_LN("AP OTA softAP start failed");
    return false;
  }

  g_apOtaServer.begin();
  g_apStartedMs = millis();
  g_apModeActive = true;
  statusLedShowApMode();

  LOG("AP OTA started: SSID=%s channel=%u IP=%s", ssid, ESPNOW_CHANNEL,
      WiFi.softAPIP().toString().c_str());
  return true;
}

void apModeTask(void *parameter) {
  (void)parameter;
  LOG_LN("AP OTA task ready - waiting for notification");

  for (;;) {
    uint32_t requestedMode = 0;
    if (xTaskNotifyWait(0, UINT32_MAX, &requestedMode, portMAX_DELAY) != pdTRUE)
      continue;
    g_apMode = requestedMode == static_cast<uint32_t>(ApMode::Recovery) ? ApMode::Recovery
                                                                        : ApMode::Settings;
    configureRoutes(g_apMode);

    if (!startApMode()) {
      LOG_LN("AP OTA start request failed - restarting ESP32");
#if USE_DEBUG_LOG
      Serial.flush();
#endif
      vTaskDelay(pdMS_TO_TICKS(300));
      ESP.restart();
    }

    while (g_apModeActive) {
      g_apOtaServer.handleClient();
      if (!g_updateSessionStarted && millis() - g_apStartedMs >= AP_OTA_AUTO_RESTART_TIMEOUT_MS) {
        LOG_LN("AP OTA timeout - restarting ESP32");
#if USE_DEBUG_LOG
        Serial.flush();
#endif
        ESP.restart();
      }
      vTaskDelay(pdMS_TO_TICKS(AP_OTA_SERVICE_PERIOD_MS));
    }
  }
}

} // namespace

bool apOtaBegin() {
  if (g_apModeTaskHandle != nullptr) {
    return true;
  }

  const BaseType_t result =
      xTaskCreatePinnedToCore(apModeTask, "apOta", AP_OTA_TASK_STACK, nullptr, AP_OTA_TASK_PRIORITY,
                              &g_apModeTaskHandle, AP_OTA_TASK_CORE);

  if (result != pdPASS) {
    g_apModeTaskHandle = nullptr;
    LOG_LN("AP OTA task creation failed");
    return false;
  }

  return true;
}

namespace {
void requestApMode(ApMode mode) {
  if (g_apModeTaskHandle != nullptr && !g_apModeActive) {
    xTaskNotify(g_apModeTaskHandle, static_cast<uint32_t>(mode), eSetValueWithoutOverwrite);
  }
}
} // namespace

void requestStartApMode() {
  requestApMode(ApMode::Settings);
}

void requestStartRecoveryApMode() {
  requestApMode(ApMode::Recovery);
}

bool isApModeActive() {
  return g_apModeActive;
}
