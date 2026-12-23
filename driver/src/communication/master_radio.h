#pragma once
#include <Arduino.h>
#include <esp_now.h>
#include "mirror_sensor_protocol.h"

bool masterRadioBegin(bool transportReady);
// 외부에 공개한 세션 상태이며 순간적인 RF 활성·절전 여부와는 구분한다.
// 조회 전용이다. Wi-Fi 호출, 타이머 변경, 태스크 알림을 수행하지 않는다.
bool masterRadioIsOnline();
esp_err_t masterRadioConfigureTransport();
esp_err_t masterRadioRequest(MirrorSensorCommand command, uint16_t periodMs, uint32_t requestId);
void masterRadioOnReceive(const uint8_t *mac, const uint8_t *data, int length);
void masterRadioOnSent(const uint8_t *mac, esp_now_send_status_t status);
void masterRadioSetRecoveryEnabled(bool enabled);
// AP 태스크가 Wi-Fi 모드를 바꾸기 전에 호출한다. RF 담당 태스크가 ESP-NOW 처리를
// 완료하거나 취소하고 모든 통신 타이머를 멈출 때까지 기다린다.
bool masterRadioPrepareLocalAp(uint32_t timeoutMs);
bool masterRadioHandleCommand(const char *line);
