// Virtual NVS (arduino-esp32 Preferences). Values survive resets in a text file, like flash.
#pragma once
#include "Arduino.h"

class Preferences {
 public:
  bool begin(const char* name, bool readOnly = false);
  void end() {}
  bool clear();
  bool isKey(const char* key);
  size_t putBytes(const char* key, const void* value, size_t len);
  size_t getBytes(const char* key, void* buf, size_t maxLen);
  size_t putFloat(const char* key, float v) { return putBytes(key, &v, sizeof v); }
  float getFloat(const char* key, float def = 0) { float v; return getBytes(key, &v, sizeof v) == sizeof v ? v : def; }
  size_t putInt(const char* key, int32_t v) { return putBytes(key, &v, sizeof v); }
  int32_t getInt(const char* key, int32_t def = 0) { int32_t v; return getBytes(key, &v, sizeof v) == sizeof v ? v : def; }
  size_t putUInt(const char* key, uint32_t v) { return putBytes(key, &v, sizeof v); }
  uint32_t getUInt(const char* key, uint32_t def = 0) { uint32_t v; return getBytes(key, &v, sizeof v) == sizeof v ? v : def; }
  size_t putUChar(const char* key, uint8_t v) { return putBytes(key, &v, sizeof v); }
  uint8_t getUChar(const char* key, uint8_t def = 0) { uint8_t v; return getBytes(key, &v, sizeof v) == sizeof v ? v : def; }

 private:
  char ns_[16] = {0};
};
