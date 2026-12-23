#pragma once

#include <Arduino.h>

// OTA 웹서버의 route를 준비하고 AP 전용 FreeRTOS 태스크를 생성한다.
// 실제 Wi-Fi AP는 시작하지 않으며 성공 시 태스크는 notification 대기 상태가 된다.
bool apOtaBegin();

// AP 태스크를 깨워 OTA용 AP와 웹서버를 시작한다. 이미 활성 상태이면 무시한다.
void requestStartApMode();
void requestStartRecoveryApMode();

// 다른 모듈에서 상태 표시가 필요할 때 사용한다. 상태 변수를 직접 수정하지 않는다.
bool isApModeActive();
