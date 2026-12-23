// Flash settings that start empty and forget what they are told.
#pragma once
#include <cstddef>
struct Preferences {
  void begin(const char*, bool) {} void end() {}
  float getFloat(const char*, float d) { return d; }   double getDouble(const char*, double d) { return d; }
  int getInt(const char*, int d) { return d; }         unsigned getUInt(const char*, unsigned d) { return d; }
  bool getBool(const char*, bool d) { return d; }      unsigned char getUChar(const char*, unsigned char d) { return d; }
  size_t getBytesLength(const char*) { return 0; }     size_t getBytes(const char*, void*, size_t) { return 0; }
  void putFloat(const char*, float) {} void putDouble(const char*, double) {} void putInt(const char*, int) {} void putUInt(const char*, unsigned) {}
  void putBool(const char*, bool) {}   void putUChar(const char*, unsigned char) {}  void putBytes(const char*, const void*, size_t) {}
  bool isKey(const char*) { return false; }
};
