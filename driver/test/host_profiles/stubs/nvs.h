#pragma once
#include <Preferences.h>
using nvs_handle_t = int;
constexpr int NVS_READONLY = 0, ESP_ERR_NVS_NOT_FOUND = 1;
inline int nvs_open(const char *ns, int, nvs_handle_t *out) {
  FakeNvs::accesses.push_back(std::string("probe:") + ns);
  *out = 1;
  return FakeNvs::data.count(ns) ? 0 : ESP_ERR_NVS_NOT_FOUND;
}
inline void nvs_close(nvs_handle_t) {}
