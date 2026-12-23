#include "mirror_position_storage.h"

#include <Preferences.h>
#include <nvs.h>
#include <cstring>

#include "../system/debug_log.h"

namespace {

// P1은 기존 namespace와 키를 그대로 읽는다. 마이그레이션 쓰기 없이 이전
// 펌웨어의 Normal/Reverse 기록을 그대로 사용한다.
const char *profileNamespace(MirrorProfileId profile) {
  switch (profile) {
    case MirrorProfileId::Profile1: return "mirrorPos";
    case MirrorProfileId::Profile2: return "mirrorPos2";
    default: return nullptr;
  }
}
constexpr char KEY_NORMAL[] = "normal";
constexpr char KEY_REVERSE[] = "reverse";

// 지정한 키에 정확히 MirrorPositionSet 크기의 blob이 있을 때만 읽는다.
// 길이가 다르면 이전 버전 또는 손상된 데이터로 보고 false를 반환한다.
bool readPosition(Preferences &preferences,
                  const char *key,
                  MirrorPositionSet &position) {
  if (preferences.getBytesLength(key) != sizeof(MirrorPositionSet)) {
    return false;
  }
  return preferences.getBytes(key, &position, sizeof(position)) ==
         sizeof(position);
}

// 위치 네 값을 NVS의 단일 blob으로 기록한다.
// 네 축을 개별 key로 저장하지 않아 쓰기 횟수와 부분 갱신 가능성을 줄인다.
bool writePosition(MirrorProfileId profile, const char *key,
                   const MirrorPositionSet &position) {
  const char *name = profileNamespace(profile);
  if (name == nullptr) {
    return false;
  }
  Preferences preferences;
  if (!preferences.begin(name, false)) {
    return false;
  }
  const bool success =
      preferences.putBytes(key, &position, sizeof(position)) ==
      sizeof(position);
  preferences.end();
  return success;
}

}  // namespace

bool mirrorPositionStorageLoad(MirrorProfileId profile,
                               MirrorPositionMemory &memory) {
  memory = MirrorPositionMemory{};
  const char *name = profileNamespace(profile);
  if (name == nullptr) {
    return false;
  }

  // 최초 사용으로 namespace 자체가 없으면 정상적인 빈 메모리로 처리한다.
  // 읽기 때문에 namespace를 새로 만들지 않아 부팅만으로 NVS 쓰기가 발생하지 않는다.
  nvs_handle_t readHandle = 0;
  const esp_err_t openResult =
      nvs_open(name, NVS_READONLY, &readHandle);
  if (openResult == ESP_ERR_NVS_NOT_FOUND) {
    return true;
  }
  if (openResult != ESP_OK) {
    return false;
  }
  nvs_close(readHandle);

  Preferences preferences;
  if (!preferences.begin(name, true)) {
    return false;
  }

  memory.normalValid =
      readPosition(preferences, KEY_NORMAL, memory.normal);
  memory.reverseValid =
      readPosition(preferences, KEY_REVERSE, memory.reverse);
  preferences.end();

  return true;
}

bool mirrorPositionStorageSaveNormal(MirrorProfileId profile,
                                     const MirrorPositionSet &position) {
  return writePosition(profile, KEY_NORMAL, position);
}

bool mirrorPositionStorageSaveReverse(MirrorProfileId profile,
                                      const MirrorPositionSet &position) {
  return writePosition(profile, KEY_REVERSE, position);
}

bool mirrorPositionStorageResetAll() {
  const MirrorPositionSet initial{1200, 1200, 1200, 1200};
  bool allSaved = true;
  for (uint8_t index = 0; index < MIRROR_PROFILE_COUNT; ++index) {
    const auto profile = static_cast<MirrorProfileId>(index);
    const bool normalSaved = mirrorPositionStorageSaveNormal(profile, initial);
    const bool reverseSaved = mirrorPositionStorageSaveReverse(profile, initial);
    allSaved = normalSaved && reverseSaved && allSaved;
  }
  if (!allSaved) return false;

  for (uint8_t index = 0; index < MIRROR_PROFILE_COUNT; ++index) {
    MirrorPositionMemory stored{};
    if (!mirrorPositionStorageLoad(static_cast<MirrorProfileId>(index), stored) ||
        !stored.normalValid || !stored.reverseValid ||
        std::memcmp(&stored.normal, &initial, sizeof(initial)) != 0 ||
        std::memcmp(&stored.reverse, &initial, sizeof(initial)) != 0) {
      return false;
    }
  }
  return true;
}

