#pragma once
#include <map>
#include <string>
#include <vector>
#include <cstring>
#include <functional>
namespace FakeNvs {
inline std::map<std::string, std::map<std::string, std::vector<uint8_t>>> data;
inline std::vector<std::string> writes;
inline std::string failKey;
inline std::vector<std::string> accesses;
inline std::function<void()> beforeWrite;
}
class Preferences {
  std::string name;
 public:
  bool begin(const char *ns, bool readonly) {
    FakeNvs::accesses.push_back(std::string(readonly ? "ro:" : "rw:") + ns);
    name = ns;
    if (readonly) return FakeNvs::data.count(name) != 0;
    FakeNvs::data[name];
    return true;
  }
  void end() {}
  bool clear() {
    if (FakeNvs::failKey == name + ":clear") return false;
    FakeNvs::data[name].clear(); FakeNvs::writes.push_back(name + ":clear"); return true;
  }
  bool isKey(const char *key) { return FakeNvs::data[name].count(key) != 0; }
  bool remove(const char *key) { return FakeNvs::data[name].erase(key) != 0; }
  size_t getBytesLength(const char *key) { return FakeNvs::data[name][key].size(); }
  size_t getBytes(const char *key, void *out, size_t size) {
    const auto &value = FakeNvs::data[name][key];
    if (value.size() != size) return 0;
    std::memcpy(out, value.data(), size);
    return size;
  }
  bool getBool(const char *key, bool fallback) {
    const auto &value = FakeNvs::data[name][key];
    return value.size() == 1 ? value[0] != 0 : fallback;
  }
  size_t putBytes(const char *key, const void *value, size_t size) {
    if(FakeNvs::beforeWrite)FakeNvs::beforeWrite();
    const std::string full = name + ":" + key;
    if (full == FakeNvs::failKey) return 0;
    const auto *bytes = static_cast<const uint8_t *>(value);
    FakeNvs::data[name][key] = std::vector<uint8_t>(bytes, bytes + size);
    FakeNvs::writes.push_back(full);
    return size;
  }
  size_t putBool(const char *key, bool value) {
    const uint8_t byte = value;
    return putBytes(key, &byte, 1);
  }
};
