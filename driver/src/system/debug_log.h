#pragma once

#include <Arduino.h>

#include "../mirror_config.h"

// ============================================================================
// 디버깅용 시리얼 로그 공통 설정
// ============================================================================
// 0: 모든 LOG 계열 출력을 컴파일 단계에서 제거
// 1: 함수 이름을 포함한 디버깅 로그 출력
//
// 앞으로 새로 추가하는 디버깅 출력도 Serial.print()를 직접 호출하지 않고
// LOG(), LOG_LN(), LOG_RAW() 중 하나를 사용한다.
//
// platformio.ini의 build_flags에 -DUSE_DEBUG_LOG=1을 넣어도 활성화할 수 있다.
#if USE_DEBUG_LOG

// 문자열 또는 String으로 변환 가능한 값을 함수 이름과 함께 한 줄 출력한다.
#define LOG_LN(x)                                                          \
  do {                                                                     \
    Serial.printf("[%s] %s\n", __func__, String(x).c_str());              \
  } while (0)

// printf 형식 로그. 매크로에서 함수 이름과 마지막 줄바꿈을 자동 추가한다.
#define LOG(fmt, ...)                                                      \
  do {                                                                     \
    Serial.printf("[%s] " fmt "\n", __func__, ##__VA_ARGS__);             \
  } while (0)

// 함수 이름과 줄바꿈 없이 원문 그대로 출력할 때 사용한다.
#define LOG_RAW(x)                                                         \
  do {                                                                     \
    Serial.print(x);                                                       \
  } while (0)

#else

// 로그가 꺼진 경우 인수도 평가하지 않는 빈 문장으로 치환한다.
#define LOG(fmt, ...) do { } while (0)
#define LOG_LN(x) do { } while (0)
#define LOG_RAW(x) do { } while (0)

#endif
