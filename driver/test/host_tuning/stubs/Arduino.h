#pragma once
#include "../../host_profiles/stubs/Arduino.h"
#include <string>
#include <type_traits>
class String : public std::string {
 public:
  using std::string::string;
  String() = default;
  String(const std::string &s) : std::string(s) {}
  template<class T, typename std::enable_if<std::is_integral<T>::value,int>::type = 0>
  String(T n) : std::string(std::to_string(n)) {}
};
