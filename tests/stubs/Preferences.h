// NVS stand-in: one in-memory store shared by every Preferences object, so
// values written by one part of the firmware are visible to another, as on
// the device. Tests can clear it with nvsStore().clear().
#pragma once
#include "Arduino.h"

inline std::map<std::string, std::string> &nvsStore()
{
  static std::map<std::string, std::string> store;
  return store;
}

class Preferences {
 public:
  bool begin(const char *ns, bool = false) { ns_ = ns; return true; }
  void end() {}

  uint32_t getUInt(const char *k, uint32_t d = 0) { auto v = get(k); return v ? strtoul(v->c_str(), nullptr, 10) : d; }
  size_t putUInt(const char *k, uint32_t v) { set(k, std::to_string(v)); return 4; }
  unsigned long getULong(const char *k, unsigned long d = 0) { auto v = get(k); return v ? strtoul(v->c_str(), nullptr, 10) : d; }
  size_t putULong(const char *k, unsigned long v) { set(k, std::to_string(v)); return 4; }
  float getFloat(const char *k, float d = 0) { auto v = get(k); return v ? strtof(v->c_str(), nullptr) : d; }
  size_t putFloat(const char *k, float v) { set(k, std::to_string(v)); return 4; }
  String getString(const char *k, const String &d = String()) { auto v = get(k); return v ? String(*v) : d; }
  size_t putString(const char *k, const String &v) { set(k, v.s); return v.length(); }

 private:
  std::string ns_;
  std::string key(const char *k) const { return ns_ + "/" + k; }
  const std::string *get(const char *k) {
    auto it = nvsStore().find(key(k));
    return it == nvsStore().end() ? nullptr : &it->second;
  }
  void set(const char *k, const std::string &v) { nvsStore()[key(k)] = v; }
};
