#include "lead_stop_learning.h"

#include <Preferences.h>
#include <nvs.h>

#include "../system/debug_log.h"
#include "../mirror_config.h"
#include "../storage/mirror_tuning.h"

namespace {

constexpr char SETTINGS_NAMESPACE[] = "mirrorLearnCfg";
constexpr char DATA_NAMESPACE[] = "mirrorLead";
constexpr char ENABLED_KEY[] = "enabled";
constexpr uint32_t RECORD_VERSION = 1;
const char *const ITEM_KEYS[LEAD_STOP_LEARNING_ITEM_COUNT] = {"lhi", "lhd", "lvi", "lvd",
                                                              "rhi", "rhd", "rvi", "rvd"};

struct LearningRecord {
  uint32_t version = RECORD_VERSION;
  int32_t adjustmentMv = 0;
  int16_t streak = 0; // +: 지나침, -: 덜 감
  uint16_t reserved = 0;
};

static_assert(sizeof(LearningRecord) == 12, "Learning record format changed");

bool g_enabled = false; // Begin 이후 읽기 전용. AP는 다음 부팅 설정만 저장한다.
LearningRecord g_records[LEAD_STOP_LEARNING_ITEM_COUNT]{};

struct LearningEnvelope {
  LearningRecord record;
  uint32_t generation;
};

uint32_t g_learningGeneration = 0;

bool readLearningRecord(Preferences &p, uint8_t index, uint32_t generation,
                        LearningRecord &record) {
  record = LearningRecord{};
  if (!p.isKey(ITEM_KEYS[index]))
    return true;
  const size_t size = p.getBytesLength(ITEM_KEYS[index]);
  if (size == sizeof(LearningRecord)) {
    if (generation != 0)
      return true; // 이전 형식의 기록은 세대 번호 0에 속한다.
    if (p.getBytes(ITEM_KEYS[index], &record, sizeof(record)) != sizeof(record))
      return false;
  } else if (size == sizeof(LearningEnvelope)) {
    LearningEnvelope e{};
    if (p.getBytes(ITEM_KEYS[index], &e, sizeof(e)) != sizeof(e))
      return false;
    if (e.generation != generation)
      return true;
    record = e.record;
  } else
    return false;
  return record.version == RECORD_VERSION && record.reserved == 0 && record.streak >= -254 &&
         record.streak <= 254;
}

uint8_t itemIndex(bool left, bool vertical, bool increasing) {
  return (left ? 0 : 4) + (vertical ? 2 : 0) + (increasing ? 0 : 1);
}

// 읽기만 할 때 빈 namespace를 만들지 않는다.
bool namespaceExists(const char *name, bool &exists) {
  nvs_handle_t handle = 0;
  const esp_err_t result = nvs_open(name, NVS_READONLY, &handle);
  exists = result == ESP_OK;
  if (exists)
    nvs_close(handle);
  return result == ESP_OK || result == ESP_ERR_NVS_NOT_FOUND;
}

bool saveRecord(uint8_t index, const LearningRecord &record) {
  Preferences preferences;
  if (!preferences.begin(DATA_NAMESPACE, false))
    return false;
  const LearningEnvelope envelope{record, g_learningGeneration};
  const bool saved =
      g_learningGeneration == 0
          ? preferences.putBytes(ITEM_KEYS[index], &record, sizeof(record)) == sizeof(record)
          : preferences.putBytes(ITEM_KEYS[index], &envelope, sizeof(envelope)) == sizeof(envelope);
  preferences.end();
  return saved;
}

} // namespace

bool leadStopLearningReadEnabledSetting(bool &enabled) {
  enabled = LEAD_STOP_LEARNING_DEFAULT_ENABLED;
  bool exists = false;
  if (!namespaceExists(SETTINGS_NAMESPACE, exists))
    return false;
  if (!exists)
    return true;
  Preferences preferences;
  if (!preferences.begin(SETTINGS_NAMESPACE, true))
    return false;
  enabled = preferences.getBool(ENABLED_KEY, enabled);
  preferences.end();
  return true;
}

bool leadStopLearningSaveEnabledSetting(bool enabled) {
  Preferences preferences;
  if (!preferences.begin(SETTINGS_NAMESPACE, false))
    return false;
  const bool saved = preferences.putBool(ENABLED_KEY, enabled) == 1;
  preferences.end();
  return saved;
}

bool leadStopLearningResetStored() {
  bool exists = false;
  if (!namespaceExists(DATA_NAMESPACE, exists))
    return false;
  if (!exists)
    return true;
  Preferences preferences;
  if (!preferences.begin(DATA_NAMESPACE, false))
    return false;
  const bool ok = preferences.clear();
  preferences.end();
  return ok;
}

bool leadStopLearningBegin() {
  g_enabled = false;
  for (auto &record : g_records)
    record = LearningRecord{};
  if (!mirrorTuningLoadedValid())
    return false;
  g_learningGeneration = mirrorTuningLearningGeneration();
  bool configured = false;
  if (!leadStopLearningReadEnabledSetting(configured))
    return false;
  if (!configured)
    return true; // OFF에서는 학습 namespace도 열지 않는다.

  bool exists = false;
  if (!namespaceExists(DATA_NAMESPACE, exists))
    return false;
  if (exists) {
    Preferences preferences;
    if (!preferences.begin(DATA_NAMESPACE, true))
      return false;
    for (uint8_t index = 0; index < LEAD_STOP_LEARNING_ITEM_COUNT; ++index) {
      if (!preferences.isKey(ITEM_KEYS[index]))
        continue;
      LearningRecord record{};
      if (!readLearningRecord(preferences, index, g_learningGeneration, record)) {
        preferences.end();
        LOG_LN("invalid lead-stop learning record - learning disabled for this boot");
        return false;
      }
      g_records[index] = record;
    }
    preferences.end();
  }
  g_enabled = true;
  return true;
}

bool leadStopLearningIsEnabled() {
  return g_enabled;
}

bool leadStopLearningReadStoredSnapshot(LeadStopLearningStoredSnapshot &snapshot) {
  snapshot = LeadStopLearningStoredSnapshot{};
  MirrorTuning storedTuning{};
  uint32_t generation = 0;
  if (!mirrorTuningReadStoredWithGeneration(storedTuning, generation))
    return false;
  bool exists = false;
  if (!namespaceExists(DATA_NAMESPACE, exists))
    return false;
  if (!exists) {
    for (auto &valid : snapshot.valid)
      valid = true;
    return true;
  }
  Preferences preferences;
  if (!preferences.begin(DATA_NAMESPACE, true))
    return false;
  bool allValid = true;
  for (uint8_t index = 0; index < LEAD_STOP_LEARNING_ITEM_COUNT; ++index) {
    if (!preferences.isKey(ITEM_KEYS[index])) {
      snapshot.valid[index] = true;
      continue;
    }
    LearningRecord record{};
    if (!readLearningRecord(preferences, index, generation, record)) {
      allValid = false;
      continue;
    }
    snapshot.adjustmentMv[index] = record.adjustmentMv;
    snapshot.valid[index] = true;
  }
  preferences.end();
  return allValid;
}

int32_t leadStopLearningAdjustment(bool left, bool vertical, bool increasing) {
  return g_enabled ? g_records[itemIndex(left, vertical, increasing)].adjustmentMv : 0;
}

void leadStopLearningObserve(LeadStopLearningBatch &batch, bool left, bool vertical,
                             bool increasing, uint16_t currentMv, uint16_t targetMv) {
  if (!g_enabled || !batch.valid)
    return;
  const uint8_t index = itemIndex(left, vertical, increasing);
  const uint8_t bit = static_cast<uint8_t>(1U << index);
  if (batch.observedMask & bit)
    return; // 같은 이동/축을 중복 집계하지 않는다.
  const int32_t voltageError = static_cast<int32_t>(currentMv) - targetMv;
  const int32_t travelError = increasing ? voltageError : -voltageError;
  batch.outcomes[index] = travelError > static_cast<int32_t>(mirrorTuning().overshootMv)     ? 1
                          : travelError < -static_cast<int32_t>(mirrorTuning().undershootMv) ? -1
                                                                                             : 0;
  batch.observedMask |= bit;
}

bool leadStopLearningCommit(LeadStopLearningBatch &batch) {
  if (!g_enabled || !batch.valid) {
    batch = LeadStopLearningBatch{};
    batch.valid = false;
    return true;
  }
  bool allSaved = true;
  for (uint8_t index = 0; index < LEAD_STOP_LEARNING_ITEM_COUNT; ++index) {
    if (!(batch.observedMask & (1U << index)))
      continue;
    const LearningRecord &old = g_records[index];
    LearningRecord next = old;
    const int8_t outcome = batch.outcomes[index];
    if (!outcome) {
      next.streak = 0;
    } else {
      const bool same = (old.streak > 0 && outcome > 0) || (old.streak < 0 && outcome < 0);
      next.streak = same ? old.streak + outcome : outcome;
      if (next.streak >= static_cast<int16_t>(mirrorTuning().learningStreak) ||
          next.streak <= -static_cast<int16_t>(mirrorTuning().learningStreak)) {
        const int64_t adjusted =
            static_cast<int64_t>(old.adjustmentMv) +
            static_cast<int32_t>(outcome) * static_cast<int32_t>(mirrorTuning().learningStepMv);
        // 500mV 학습 판정 기준과 무관한 자료형 오버플로 방지 한계다.
        next.adjustmentMv = adjusted > INT32_MAX   ? INT32_MAX
                            : adjusted < INT32_MIN ? INT32_MIN
                                                   : static_cast<int32_t>(adjusted);
        next.streak = 0;
      }
    }
    if (next.adjustmentMv == old.adjustmentMv && next.streak == old.streak)
      continue;
    if (saveRecord(index, next)) {
      g_records[index] = next;
      LOG("lead-stop learned: item=%u adjustment=%ldmV streak=%d", index,
          static_cast<long>(next.adjustmentMv), next.streak);
    } else {
      allSaved = false;
      LOG("lead-stop learning save failed: item=%u", index);
    }
  }
  batch = LeadStopLearningBatch{};
  batch.valid = false;
  return allSaved;
}
