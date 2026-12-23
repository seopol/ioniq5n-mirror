#include "ap_ota.h"

#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_timer.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "debug_log.h"
#include "passenger_mirror_sensors.h"
#include "status_led.h"

namespace {

WebServer g_apOtaServer(AP_OTA_SERVER_PORT);
TaskHandle_t g_apModeTaskHandle = nullptr;
volatile bool g_apModeActive = false;
bool g_routesConfigured = false;

uint32_t g_lastFirmwareBytes = 0;
bool g_lastFirmwareOk = false;
bool g_updateSessionStarted = false;
bool g_updateWriteFailed = false;
uint32_t g_apStartedMs = 0;

// WebServer가 handleClient() 안에서 대기하면 AP 반복문으로 제어가 돌아오지 않을 수 있다.
// 타이머는 시간 초과 시 재부팅만 담당하고, Update와 Wi-Fi는 AP 태스크에서만 처리한다.
esp_timer_handle_t g_requestWatchdog = nullptr;
portMUX_TYPE g_requestMux = portMUX_INITIALIZER_UNLOCKED;
bool g_requestActive = false;
uint32_t g_requestStartedMs = 0;
uint32_t g_requestProgressMs = 0;

void requestWatchdogCallback(void *) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_requestMux);
  const bool expired = g_requestActive &&
      (now - g_requestProgressMs >= AP_OTA_UPLOAD_IDLE_TIMEOUT_MS ||
       now - g_requestStartedMs >= AP_OTA_UPLOAD_TOTAL_TIMEOUT_MS);
  portEXIT_CRITICAL(&g_requestMux);
  if (expired) esp_restart();
}

void recordUploadProgress() {
  portENTER_CRITICAL(&g_requestMux);
  g_requestProgressMs = millis();
  portEXIT_CRITICAL(&g_requestMux);
}

void serviceApClient() {
  portENTER_CRITICAL(&g_requestMux);
  g_requestStartedMs = g_requestProgressMs = millis();
  g_requestActive = true;
  portEXIT_CRITICAL(&g_requestMux);
  g_apOtaServer.handleClient();
  portENTER_CRITICAL(&g_requestMux);
  g_requestActive = false;
  portEXIT_CRITICAL(&g_requestMux);
}

uint32_t apAutoRestartRemainingSeconds() {
  const uint32_t elapsedMs = millis() - g_apStartedMs;
  if (elapsedMs >= AP_OTA_AUTO_RESTART_TIMEOUT_MS) {
    return 0;
  }
  return (AP_OTA_AUTO_RESTART_TIMEOUT_MS - elapsedMs + 999U) / 1000U;
}

String htmlHead(const char *title) {
  String html;
  html.reserve(4200);
  html += "<!DOCTYPE html><html lang='ko'><head>";
  html += "<meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1.0, viewport-fit=cover'>";
  html += "<meta name='apple-mobile-web-app-capable' content='yes'>";
  html += "<meta name='theme-color' content='#0b0f14'>";
  html += "<title>";
  html += title;
  html += "</title><style>";
  html += ":root{--bg:#0b0f14;--card:#111827;--txt:#e5e7eb;--muted:#9ca3af;--line:#1f2937;--ok:#22c55e;--bad:#ef4444;}";
  html += "*{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,Apple SD Gothic Neo,Malgun Gothic,sans-serif;}";
  html += "body{margin:0;background:var(--bg);color:var(--txt);}";
  html += ".wrap{max-width:760px;margin:0 auto;padding:18px;}";
  html += "h1{font-size:22px;margin:6px 0 14px;letter-spacing:-.2px;}";
  html += "h2{font-size:16px;margin:0 0 10px;}";
  html += "p{margin:6px 0;color:var(--muted);font-size:14px;line-height:1.45;}";
  html += ".card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:14px;margin:12px 0;}";
  html += ".pill{display:inline-block;padding:5px 10px;border:1px solid var(--line);border-radius:999px;font-size:12px;color:var(--muted);}";
  html += "label{display:block;font-size:13px;color:var(--muted);margin:8px 0 6px;}";
  html += "input[type=file]{width:100%;padding:12px;border:1px solid var(--line);border-radius:14px;background:#0f172a;color:var(--txt);font-size:16px;}";
  html += ".btn{width:100%;padding:13px 14px;border:0;border-radius:14px;font-size:16px;font-weight:800;cursor:pointer;}";
  html += ".btn:disabled{opacity:.55;cursor:not-allowed;}";
  html += ".btn-primary{background:var(--ok);color:#052e16;}";
  html += ".btn-ghost{background:transparent;border:1px solid var(--line);color:var(--txt);}";
  html += ".hint{font-size:12px;color:var(--muted);margin-top:8px;}";
  html += ".progress{display:none;margin-top:10px;padding:10px;border-radius:14px;border:1px solid var(--line);background:#0f172a;color:var(--muted);font-size:13px;}";
  html += ".spin{display:inline-block;width:12px;height:12px;border:2px solid #334155;border-top-color:var(--txt);border-radius:50%;animation:sp .9s linear infinite;margin-right:8px;vertical-align:-2px;}";
  html += "@keyframes sp{to{transform:rotate(360deg);}}";
  html += ".status{display:flex;gap:10px;align-items:flex-start;}";
  html += ".icon{flex:0 0 auto;width:34px;height:34px;border-radius:12px;display:flex;align-items:center;justify-content:center;font-weight:900;}";
  html += ".icon.ok{background:rgba(34,197,94,.18);border:1px solid rgba(34,197,94,.35);color:var(--ok);}";
  html += ".icon.bad{background:rgba(239,68,68,.15);border:1px solid rgba(239,68,68,.35);color:var(--bad);}";
  html += ".big{font-size:18px;font-weight:900;margin:0;color:var(--txt);}";
  html += ".mono{font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:12px;color:var(--muted);line-height:1.6;}";
  html += "</style></head><body><div class='wrap'>";
  return html;
}

String htmlFoot() {
  return "</div></body></html>";
}

void sendResultPage(bool ok) {
  g_apOtaServer.sendHeader("Cache-Control", "no-store");
  g_apOtaServer.sendHeader("Connection", "close");

  String html = htmlHead("5N Passenger Mirror OTA 결과");
  html += "<h1>5N Passenger Mirror</h1>";
  html += "<div class='card'><div class='status'>";
  html += ok ? "<div class='icon ok'>✓</div>" :
               "<div class='icon bad'>!</div>";
  html += "<div><p class='big'>";
  html += ok ? "업데이트 성공" : "업데이트 실패";
  html += "</p><div class='mono' style='margin-top:6px;'>전송 바이트: ";
  html += String(g_lastFirmwareBytes);
  html += " bytes<br>";
  html += ok ? "잠시 후 조수석 보드가 재부팅됩니다." :
               "파일과 전원을 확인 후 다시 시도하세요.";
  html += "</div></div></div></div>";

  if (!ok) {
    html += "<div class='card'><form method='GET' action='/' style='margin:0;'>";
    html += "<button class='btn btn-ghost' type='submit'>다시 시도</button>";
    html += "</form></div>";
  }

  html += htmlFoot();
  g_apOtaServer.send(ok ? 200 : 500,
                     "text/html; charset=utf-8", html);
}

void handleRoot() {
  g_apOtaServer.sendHeader("Cache-Control", "no-store");

  String html = htmlHead("5N Passenger Mirror OTA");
  html += "<h1>5N Passenger Mirror</h1>";
  html += "<p class='pill'>AP: ";
  html += AP_OTA_SSID;
  html += "</p>";
  html += "<div class='card'><h2>조수석 보드 펌웨어 OTA 업데이트</h2>";
  html += "<p>업데이트 중에는 차량 전원을 끄지 마세요.</p>";
  html += "<p>자동 재부팅까지 남은 시간: <strong id='restartCountdown'>";
  html += String(apAutoRestartRemainingSeconds());
  html += "초</strong></p>";
  html += "<form id='fwForm' method='POST' action='/update' enctype='multipart/form-data'>";
  html += "<label>조수석 펌웨어 파일 선택</label>";
  html += "<input id='fwFile' type='file' name='update' accept='.bin,application/octet-stream' required>";
  html += "<div style='margin-top:10px;'><button id='fwButton' class='btn btn-primary' type='submit'>업데이트</button></div>";
  html += "<div id='fwProgress' class='progress'><span class='spin'></span>펌웨어 업로드 중...<br>완료되면 결과 화면으로 이동합니다.</div>";
  html += "<div class='hint'>이 조수석 프로젝트에서 생성된 firmware.bin을 선택하세요. 성공 시 자동 재부팅됩니다.</div>";
  html += "</form></div>";
  html += "<div class='card'><h2>장치 재부팅</h2>";
  html += "<p>펌웨어를 올리지 않고 조수석 보드만 바로 재부팅합니다.</p>";
  html += "<form method='POST' action='/restart' style='margin:10px 0 0;'>";
  html += "<button id='restartButton' class='btn btn-ghost' type='submit'>지금 재부팅</button>";
  html += "</form></div>";
  // 파일 입력란을 비활성화하면 멀티파트 요청에서 파일이 제외될 수 있으므로
  // 중복 제출 방지를 위한 submit 버튼만 잠근다.
  html += "<script>";
  html += "let remain=" + String(apAutoRestartRemainingSeconds()) + ";";
  html += "const cd=document.getElementById('restartCountdown');";
  html += "function drawTime(){const m=Math.floor(remain/60),s=remain%60;cd.textContent=m+':'+String(s).padStart(2,'0');}";
  html += "drawTime();setInterval(function(){if(remain>0){remain--;drawTime();}},1000);";
  html += "document.getElementById('fwForm').addEventListener('submit',function(){";
  html += "document.getElementById('fwButton').disabled=true;";
  html += "document.getElementById('restartButton').disabled=true;";
  html += "document.getElementById('fwProgress').style.display='block';";
  html += "cd.textContent='업로드 중';});";
  html += "</script>";
  html += htmlFoot();

  g_apOtaServer.send(200, "text/html; charset=utf-8", html);
}

void handleFirmwareUpload() {
  HTTPUpload &upload = g_apOtaServer.upload();

  if (upload.status == UPLOAD_FILE_START) {
    recordUploadProgress();
    // 업로드를 시작했다면 전송 중 자동 재부팅을 막고, 실패 시 다시 5분을 준다.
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
    if (upload.currentSize > 0) recordUploadProgress();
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
    recordUploadProgress();
    if (g_updateSessionStarted && !g_updateWriteFailed &&
        g_lastFirmwareBytes > 0 && Update.end(true)) {
      g_lastFirmwareOk = true;
      LOG("OTA upload completed: %lu bytes",
          static_cast<unsigned long>(g_lastFirmwareBytes));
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
    recordUploadProgress();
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
  const bool ok = g_lastFirmwareOk && g_lastFirmwareBytes > 0 &&
                  !Update.hasError();
  sendResultPage(ok);

  if (!ok) {
    Update.abort();
    return;
  }

  vTaskDelay(pdMS_TO_TICKS(AP_OTA_RESTART_DELAY_MS));
  ESP.restart();
}

void handleManualRestart() {
  g_apOtaServer.sendHeader("Cache-Control", "no-store");
  g_apOtaServer.sendHeader("Connection", "close");

  String html = htmlHead("5N Passenger Mirror 재부팅");
  html += "<h1>5N Passenger Mirror</h1>";
  html += "<div class='card'><div class='status'>";
  html += "<div class='icon ok'>✓</div>";
  html += "<div><p class='big'>재부팅을 시작합니다</p>";
  html += "<div class='mono' style='margin-top:6px;'>잠시 후 조수석 보드가 다시 시작됩니다.</div>";
  html += "</div></div></div>";
  html += htmlFoot();
  g_apOtaServer.send(200, "text/html; charset=utf-8", html);

  LOG_LN("manual restart requested from passenger AP web page");
#if USE_DEBUG_LOG
  Serial.flush();
#endif
  vTaskDelay(pdMS_TO_TICKS(AP_OTA_RESTART_DELAY_MS));
  ESP.restart();
}

void configureRoutes() {
  if (g_routesConfigured) {
    return;
  }

  g_apOtaServer.on("/", HTTP_GET, handleRoot);
  g_apOtaServer.on("/update", HTTP_POST,
                   handleFirmwareUpdate, handleFirmwareUpload);
  g_apOtaServer.on("/restart", HTTP_POST, handleManualRestart);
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

  // ESP-NOW ACK를 보낸 STA를 유지하고 같은 채널의 AP+STA 모드로 전환한다.
  if (!WiFi.mode(WIFI_AP_STA)) {
    LOG_LN("passenger AP OTA Wi-Fi AP+STA mode setup failed");
    return false;
  }

  if (!WiFi.softAP(AP_OTA_SSID, AP_OTA_PASSWORD, ESPNOW_CHANNEL, 0,
                   AP_OTA_MAX_CONNECTIONS)) {
    LOG_LN("passenger AP OTA softAP start failed");
    return false;
  }

  if (esp_timer_start_periodic(g_requestWatchdog, 1000000) != ESP_OK) {
    LOG_LN("passenger AP OTA request watchdog start failed");
    return false;
  }
  g_apOtaServer.begin();
  g_apStartedMs = millis();
  g_apModeActive = true;
  statusLedShowApMode();
  LOG("passenger AP OTA started: SSID=%s channel=%u IP=%s",
      AP_OTA_SSID, ESPNOW_CHANNEL,
      WiFi.softAPIP().toString().c_str());
  return true;
}

void apModeTask(void *parameter) {
  (void)parameter;
  LOG_LN("passenger AP OTA task ready - waiting for notification");

  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    if (!startApMode()) {
      LOG_LN("passenger AP OTA start request failed - restarting ESP32");
#if USE_DEBUG_LOG
      Serial.flush();
#endif
      vTaskDelay(pdMS_TO_TICKS(300));
      ESP.restart();
    }

    while (g_apModeActive) {
      serviceApClient();
      if (!g_updateSessionStarted &&
          millis() - g_apStartedMs >= AP_OTA_AUTO_RESTART_TIMEOUT_MS) {
        LOG_LN("passenger AP OTA timeout - restarting ESP32");
#if USE_DEBUG_LOG
        Serial.flush();
#endif
        ESP.restart();
      }
      vTaskDelay(pdMS_TO_TICKS(AP_OTA_SERVICE_PERIOD_MS));
    }
  }
}

}  // 익명 네임스페이스 끝

bool apOtaBegin() {
  if (g_apModeTaskHandle != nullptr) {
    return true;
  }

  configureRoutes();
  esp_timer_create_args_t timerArgs{};
  timerArgs.callback = requestWatchdogCallback;
  timerArgs.dispatch_method = ESP_TIMER_TASK;
  timerArgs.name = "otaRequestWatchdog";
  if (esp_timer_create(&timerArgs, &g_requestWatchdog) != ESP_OK) {
    return false;
  }
  const BaseType_t result = xTaskCreatePinnedToCore(
      apModeTask,
      "passengerApOta",
      AP_OTA_TASK_STACK,
      nullptr,
      AP_OTA_TASK_PRIORITY,
      &g_apModeTaskHandle,
      AP_OTA_TASK_CORE);

  if (result != pdPASS) {
    esp_timer_delete(g_requestWatchdog);
    g_requestWatchdog = nullptr;
    g_apModeTaskHandle = nullptr;
    LOG_LN("passenger AP OTA task creation failed");
    return false;
  }

  return true;
}

void requestStartApMode() {
  // 운전석의 EnterApMode 명령을 ACK한 센서 태스크가 이 전용 태스크를 깨운다.
  if (g_apModeTaskHandle != nullptr && !g_apModeActive) {
    xTaskNotifyGive(g_apModeTaskHandle);
  }
}

bool isApModeActive() {
  return g_apModeActive;
}
