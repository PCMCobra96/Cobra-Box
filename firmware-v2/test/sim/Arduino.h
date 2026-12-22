// Host-side stand-in for the Arduino core: just enough for obd.cpp + box.h, with a virtual clock.
#pragma once
#include <string>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <ctime>
#include <algorithm>
#include <deque>
#include <functional>
using std::min; using std::max; using std::isnan;
#ifndef NAN
#define NAN __builtin_nanf("")
#endif
template <class T, class L, class H> T constrain(T x, L lo, H hi) { return x < lo ? lo : (x > hi ? hi : x); }
uint32_t millis();
void delay(uint32_t ms);
#define SERIAL_8N1 0
class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float v, int d = 2) { char b[40]; snprintf(b, sizeof b, "%.*f", d, v); s = b; }
  String(double v, int d = 2) { char b[40]; snprintf(b, sizeof b, "%.*f", d, v); s = b; }
  const char* c_str() const { return s.c_str(); }
  unsigned length() const { return s.size(); }
  int indexOf(const String& x, unsigned from = 0) const { auto p = s.find(x.s, from); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char c, unsigned from = 0) const { auto p = s.find(c, from); return p == std::string::npos ? -1 : (int)p; }
  int lastIndexOf(char c) const { auto p = s.rfind(c); return p == std::string::npos ? -1 : (int)p; }
  String substring(unsigned a, unsigned b = 0xFFFFFFFF) const { if (a > s.size()) return String(); return String(s.substr(a, (b > s.size() ? s.size() : b) - a)); }
  bool startsWith(const String& x) const { return s.compare(0, x.s.size(), x.s) == 0; }
  bool endsWith(const String& x) const { return s.size() >= x.s.size() && s.compare(s.size() - x.s.size(), x.s.size(), x.s) == 0; }
  void replace(const String& a, const String& b) { if (a.s.empty()) return; size_t p = 0; while ((p = s.find(a.s, p)) != std::string::npos) { s.replace(p, a.s.size(), b.s); p += b.s.size(); } }
  void trim() { size_t a = s.find_first_not_of(" \t\r\n"); if (a == std::string::npos) { s.clear(); return; } size_t b = s.find_last_not_of(" \t\r\n"); s = s.substr(a, b - a + 1); }
  void toUpperCase() { for (auto& c : s) c = toupper((unsigned char)c); }
  void remove(unsigned i) { if (i < s.size()) s.erase(i); }
  long toInt() const { return atol(s.c_str()); }
  float toFloat() const { return atof(s.c_str()); }
  void reserve(unsigned) {}
  char operator[](unsigned i) const { return s[i]; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator==(const char* o) const { return s == o; }
  bool operator!=(const String& o) const { return s != o.s; }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += o; return *this; }
  String& operator+=(char c) { s += c; return *this; }
  String& operator+=(int v) { s += std::to_string(v); return *this; }
  String& operator+=(unsigned v) { s += std::to_string(v); return *this; }
  std::string::const_iterator begin() const { return s.begin(); }
  std::string::const_iterator end() const { return s.end(); }
};
inline String operator+(const String& a, const String& b) { return String(a.s + b.s); }
inline String operator+(const String& a, const char* b) { return String(a.s + b); }
inline String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
inline String operator+(const String& a, char b) { return String(a.s + b); }
class Print {
 public:
  virtual size_t write(uint8_t c) = 0;
  size_t print(const String& x) { for (char c : x.s) write(c); return x.s.size(); }
  size_t print(const char* x) { return print(String(x)); }
  size_t print(char c) { return write(c); }
  size_t println(const String& x = String()) { print(x); write('\r'); write('\n'); return 0; }
  size_t println(const char* x) { return println(String(x)); }
  int printf(const char* f, ...) __attribute__((format(printf, 2, 3)));
};
class ConsoleSerial : public Print {
 public:
  size_t write(uint8_t c) override;
  void begin(int) {}
  int available() { return 0; }
  int read() { return -1; }
};
extern ConsoleSerial Serial;
class HardwareSerial : public Print {
 public:
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  void begin(uint32_t b, int, int, int);
  void updateBaudRate(uint32_t b);
  void setRxBufferSize(int) {}
  int available();
  int read();
  void flush() {}
};
extern HardwareSerial Serial1;
