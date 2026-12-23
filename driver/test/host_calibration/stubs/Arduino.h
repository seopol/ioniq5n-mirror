#pragma once

#include "../../host_profiles/stubs/Arduino.h"
#include <cstdarg>
#include <cstdio>
#include <sstream>
#include <string>

constexpr int HEX = 16;

// 시리얼만 RAM 문자열로 대체한다. 타이머/FreeRTOS 선언은 기존 호스트 스텁 공유.
struct CalibrationTestSerial {
  std::string output;

  template <typename T> void print(const T &value) {
    std::ostringstream stream;
    stream << value;
    output += stream.str();
  }
  void print(uint8_t value, int) { print(static_cast<unsigned>(value)); }
  void println() { output += '\n'; }
  template <typename T> void println(const T &value) {
    print(value);
    println();
  }
  void printf(const char *format, ...) {
    char buffer[512];
    va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(buffer, sizeof(buffer), format, arguments);
    va_end(arguments);
    output += buffer;
  }
};

inline CalibrationTestSerial Serial;
