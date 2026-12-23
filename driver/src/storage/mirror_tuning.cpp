#include "mirror_tuning.h"
#include <Preferences.h>
#include <nvs.h>
#include <string.h>

namespace {
constexpr char TUNING_NAMESPACE[] = "mirrorTune";
constexpr char TUNING_KEY[] = "values";

struct TuningRecord {
  uint32_t version;
  MirrorTuningLegacy value;
  uint32_t checksum;
};

static_assert(sizeof(MirrorTuningLegacy) == 52 && sizeof(TuningRecord) == 60,
              "Update tuning record version when changing layout");

struct TuningRecordV2 {
  uint32_t version;
  MirrorTuningLegacy value;
  uint32_t generation, checksum;
};

static_assert(sizeof(TuningRecordV2) == 64, "Tuning v2 layout");

struct TuningRecordV3 {
  uint32_t version;
  MirrorTuning value;
  uint32_t generation, checksum;
};

static_assert(sizeof(MirrorTuning) == 56 && sizeof(TuningRecordV3) == 68, "Tuning v3 layout");
static_assert(offsetof(MirrorTuning, initialSkipMv) == sizeof(MirrorTuningLegacy),
              "Legacy tuning prefix");

MirrorTuning upgradeTuning(const MirrorTuningLegacy &legacy) {
  MirrorTuning value = mirrorTuningDefaults();
  memcpy(&value, &legacy, sizeof(legacy));
  return value;
}

MirrorTuning g_tuning = mirrorTuningDefaults();
uint32_t g_tuningGeneration = 0;
bool g_tuningLoadedValid = true;

template <class T> uint32_t tuningChecksum(const T &record) {
  const auto *bytes = reinterpret_cast<const uint8_t *>(&record);
  uint32_t hash = 2166136261U;
  for (size_t i = 0; i < sizeof(record) - sizeof(record.checksum); ++i)
    hash = (hash ^ bytes[i]) * 16777619U;
  return hash;
}
}

MirrorTuning mirrorTuningDefaults() {
  MirrorTuning value{};
  value.slotMs = MIRROR_TX_SLOT_INTERVAL_MS;
  value.initialSkipMv = INITIAL_TRACKING_SKIP_MV;
  value.initialSettleMs = INITIAL_MOVE_SETTLE_TIME_MS;
  value.correctionSettleMs = CORRECTION_SETTLE_TIME_MS;
  value.noCorrectionMv = FINAL_NO_CORRECTION_MV;
  value.twoFrameMv = FINAL_TWO_FRAME_THRESHOLD_MV;
  value.overshootMv = LEAD_STOP_LEARNING_OVERSHOOT_THRESHOLD_MV;
  value.undershootMv = LEAD_STOP_LEARNING_UNDERSHOOT_THRESHOLD_MV;
  value.learningStreak = LEAD_STOP_LEARNING_REQUIRED_STREAK;
  value.learningStepMv = LEAD_STOP_LEARNING_STEP_MV;
  for (uint8_t side = 0; side < 2; ++side)
    for (uint8_t axis = 0; axis < 2; ++axis)
      value.leadStop[side][axis] = LEAD_STOP_MV[side][axis];
  return value;
}

const MirrorTuning &mirrorTuning() {
  return g_tuning;
}

const char *mirrorTuningError(const MirrorTuning &v) {
  if (v.slotMs <= CONTROL_TASK_PERIOD_MS || v.slotMs > 500)
    return "송신 간격은 제어 확인 주기보다 길고, 500ms 이하여야 합니다.";
  if (!v.initialSettleMs || v.initialSettleMs > 2000 || !v.correctionSettleMs ||
      v.correctionSettleMs > 1000)
    return "안정화 시간은 첫 이동 1~2000ms, 추가 보정 1~1000ms로 입력하세요.";
  if (v.initialSkipMv > 3100)
    return "최초 추종 생략 범위는 0~3100mV로 입력하세요.";
  if (v.twoFrameMv > 3100 || v.noCorrectionMv >= v.twoFrameMv)
    return "2회 보정 기준은 보정 생략 범위보다 커야 하며, 3100mV 이하여야 합니다.";
  if (v.overshootMv > 3100 || v.undershootMv > 3100 || !v.learningStreak ||
      v.learningStreak > 255 || !v.learningStepMv || v.learningStepMv > 1000)
    return "학습 기준은 0~3100mV, 연속 횟수는 1~255회, 조정량은 1~1000mV로 입력하세요.";
  for (const auto &side : v.leadStop)
    for (const auto &axis : side)
      if (axis.increasingMv > 1500 || axis.decreasingMv > 1500)
        return "미리 멈추는 양은 0~1500mV로 입력하세요.";
  if (2ULL * v.initialSettleMs + 2ULL * v.correctionSettleMs + 8ULL * v.slotMs >=
      CONTROL_MAX_ACTIVE_TIME_MS)
    return "대기 시간과 송신 간격의 합이 너무 큽니다. 값을 줄여 주세요.";
  return nullptr;
}

bool mirrorTuningReadStoredWithGeneration(MirrorTuning &value, uint32_t &generation) {
  value = mirrorTuningDefaults();
  generation = 0;
  nvs_handle_t handle = 0;
  const esp_err_t opened = nvs_open(TUNING_NAMESPACE, NVS_READONLY, &handle);
  if (opened == ESP_ERR_NVS_NOT_FOUND)
    return true;
  if (opened != ESP_OK)
    return false;
  nvs_close(handle);
  Preferences p;
  if (!p.begin(TUNING_NAMESPACE, true))
    return false;
  if (!p.isKey(TUNING_KEY)) {
    p.end();
    return true;
  }
  const size_t size = p.getBytesLength(TUNING_KEY);
  bool ok = false;
  if (size == sizeof(TuningRecord)) {
    TuningRecord r{};
    ok = p.getBytes(TUNING_KEY, &r, sizeof(r)) == sizeof(r) && r.version == 1 &&
         r.checksum == tuningChecksum(r) && !mirrorTuningError(upgradeTuning(r.value));
    if (ok)
      value = upgradeTuning(r.value);
  } else if (size == sizeof(TuningRecordV2)) {
    TuningRecordV2 r{};
    ok = p.getBytes(TUNING_KEY, &r, sizeof(r)) == sizeof(r) && r.version == 2 &&
         r.checksum == tuningChecksum(r) && !mirrorTuningError(upgradeTuning(r.value));
    if (ok) {
      value = upgradeTuning(r.value);
      generation = r.generation;
    }
  } else if (size == sizeof(TuningRecordV3)) {
    TuningRecordV3 r{};
    ok = p.getBytes(TUNING_KEY, &r, sizeof(r)) == sizeof(r) && r.version == 3 &&
         r.checksum == tuningChecksum(r) && !mirrorTuningError(r.value);
    if (ok) {
      value = r.value;
      generation = r.generation;
    }
  }
  p.end();
  return ok;
}

bool mirrorTuningReadStored(MirrorTuning &value) {
  uint32_t generation = 0;
  return mirrorTuningReadStoredWithGeneration(value, generation);
}

bool mirrorTuningBegin() {
  g_tuningLoadedValid = mirrorTuningReadStoredWithGeneration(g_tuning, g_tuningGeneration);
  return g_tuningLoadedValid;
}

bool mirrorTuningLoadedValid() {
  return g_tuningLoadedValid;
}

uint32_t mirrorTuningLearningGeneration() {
  return g_tuningGeneration;
}

namespace {
bool saveTuningGeneration(const MirrorTuning &value, uint32_t generation) {
  if (mirrorTuningError(value))
    return false;
  TuningRecordV3 r{};
  r.version = 3;
  r.value = value;
  r.generation = generation;
  r.checksum = tuningChecksum(r);
  Preferences p;
  if (!p.begin(TUNING_NAMESPACE, false))
    return false;
  const bool ok = p.putBytes(TUNING_KEY, &r, sizeof(r)) == sizeof(r);
  p.end();
  return ok;
}
}

bool mirrorTuningSave(const MirrorTuning &value) {
  MirrorTuning old{};
  uint32_t generation = 0;
  // 웹에서 직접 저장하면 이전 학습값을 다시 활성화하지 않고 저장 데이터를 복구할 수 있다.
  if (!mirrorTuningReadStoredWithGeneration(old, generation))
    generation = 0x80000000U; // 직접 복구할 때 이전 학습 기록을 분리한다.
  return saveTuningGeneration(value, generation);
}

bool mirrorTuningSaveAuto(const MirrorTuning &value) {
  MirrorTuning old{};
  uint32_t generation = 0;
  if (!mirrorTuningReadStoredWithGeneration(old, generation) || generation == UINT32_MAX)
    return false;
  return saveTuningGeneration(value, generation + 1);
}

bool mirrorTuningRestoreDefaults() {
  return mirrorTuningSave(mirrorTuningDefaults());
}

bool mirrorTuningParseUnsigned(const char *text, uint32_t &value) {
  if (!text || !*text)
    return false;
  uint32_t result = 0;
  for (const char *p = text; *p; ++p) {
    if (*p < '0' || *p > '9' || result > (UINT32_MAX - (*p - '0')) / 10U)
      return false;
    result = result * 10U + (*p - '0');
  }
  value = result;
  return true;
}
