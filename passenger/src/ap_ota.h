#pragma once

#include <Arduino.h>

// OTA 경로를 준비하고 AP 전용 FreeRTOS 태스크를 생성한다.
// 실제 Wi-Fi AP는 시작하지 않으며 태스크는 알림을 기다린다.
bool apOtaBegin();

// 보조석 OTA AP 시작을 요청한다. 이미 활성 상태이면 무시한다.
// 운전석 보드의 EnterApMode 명령을 ACK한 뒤 센서 태스크에서 호출한다.
void requestStartApMode();

// 상태 확인용 공개 API이며 외부에서 내부 활성 상태를 직접 수정하지 않는다.
bool isApModeActive();
