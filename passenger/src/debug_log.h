#pragma once

#include <Arduino.h>

// ============================================================================
// 디버깅용 시리얼 로그 공통 설정
// ============================================================================
// 0: 로그 코드를 컴파일 결과에서 제거
// 1: 함수 이름을 포함한 로그 출력
// platformio.ini의 build_flags에 -DUSE_DEBUG_LOG=1을 추가해도 활성화할 수 있다.
#ifndef USE_DEBUG_LOG
#define USE_DEBUG_LOG 0
#endif

#if USE_DEBUG_LOG

#define LOG_LN(x)                                                          \
  do {                                                                     \
    Serial.printf("[%s] %s\n", __func__, String(x).c_str());              \
  } while (0)

#define LOG(fmt, ...)                                                      \
  do {                                                                     \
    Serial.printf("[%s] " fmt "\n", __func__, ##__VA_ARGS__);             \
  } while (0)

#define LOG_RAW(x)                                                         \
  do {                                                                     \
    Serial.print(x);                                                       \
  } while (0)

#else

#define LOG(fmt, ...) do { } while (0)
#define LOG_LN(x) do { } while (0)
#define LOG_RAW(x) do { } while (0)

#endif
