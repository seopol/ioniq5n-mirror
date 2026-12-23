#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>
#include <cstring>

namespace fault_log {
enum class Reason : uint8_t {
  ActiveAck = 1,
  Preparation,
  MovementTimeout,
  CorrectionTx,
  InvalidSensor,
  ReverseSave,
  ManualSave,
  GearTimeout,
  PreparationAckTimeout,
  PreparationSampleTimeout,
  ReverseSampleTimeout,
  BusOff,
  BusRecovered,
  BusRecoveryFailed,
  CorrectionRecovered,
  CorrectionTimeout,
  LeverRetry,
  BusTimeout,
  CorrectionRetryFailed
};

struct Event {
  uint32_t uptimeMs;
  Reason reason;
  uint8_t gear, profile, stage;
  uint8_t lever, remoteFault, txDetail[2];
};

constexpr unsigned capacity = 10;

struct History {
  uint32_t version = 2, count = 0;
  Event entries[capacity]{}; // 최신순으로 정렬하고 하나의 NVS 블롭으로 원자적으로 저장한다.
  int32_t txErrors[capacity]{};
};

static_assert(offsetof(History, txErrors) == 128 && sizeof(History) == 168,
              "Persisted fault log layout");
constexpr char ns[] = "mirrorEvents", key[] = "history";

inline bool read(Preferences &prefs, History &h) {
  if (!prefs.isKey(key)) {
    h = History{};
    return true;
  }
  if (prefs.getBytesLength(key) == offsetof(History, txErrors)) {
    h = History{};
    if (prefs.getBytes(key, &h, 128) != 128 || h.version != 1 || h.count > capacity)
      return false;
    h.version = 2;
    return true;
  }
  return prefs.getBytesLength(key) == sizeof(h) &&
         prefs.getBytes(key, &h, sizeof(h)) == sizeof(h) && h.version == 2 && h.count <= capacity;
}

inline bool load(History &h) {
  nvs_handle_t handle;
  const auto rc = nvs_open(ns, NVS_READONLY, &handle);
  if (rc == ESP_ERR_NVS_NOT_FOUND) {
    h = History{};
    return true;
  }
  if (rc != ESP_OK)
    return false;
  nvs_close(handle);
  Preferences prefs;
  if (!prefs.begin(ns, true))
    return false;
  const bool ok = read(prefs, h);
  prefs.end();
  return ok;
}

// 제어 태스크만 기록하며 AP에서는 전체 이력을 일관된 상태로 읽는다.
inline bool append(const Event &event, int32_t txError = 0) {
  Preferences prefs;
  if (!prefs.begin(ns, false))
    return false;
  History h{};
  bool ok = read(prefs, h);
  if (ok) {
    if (h.count < capacity)
      ++h.count;
    std::memmove(h.entries + 1, h.entries, (h.count - 1) * sizeof(Event));
    std::memmove(h.txErrors + 1, h.txErrors, (h.count - 1) * sizeof(int32_t));
    h.txErrors[0] = txError;
    h.entries[0] = event;
    ok = prefs.putBytes(key, &h, sizeof(h)) == sizeof(h);
  }
  prefs.end();
  return ok;
}
}
