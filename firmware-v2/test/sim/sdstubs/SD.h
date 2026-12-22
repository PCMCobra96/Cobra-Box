// Card model for logger_sim.cpp: files in memory. While card_dead is set, everything that would reach the card waits
// 300 ms and fails, like the Arduino SD library when the card doesn't answer (3 tries, 100 ms apart).
#pragma once
#include "Arduino.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
inline std::atomic<bool> card_dead{false}, card_mounted{false};
inline std::atomic<int> card_waits{0};
inline std::mutex card_mx; inline std::map<std::string, std::string> card_files;
inline bool card_io() { if (card_dead) { card_waits++; std::this_thread::sleep_for(std::chrono::milliseconds(300)); return false; } return card_mounted; }
#define FILE_WRITE "w"
#define FILE_APPEND "a"
#define FILE_READ "r"
struct FileStub {
  struct S { std::string name, buf; size_t pos = 0; bool bad = false; };
  std::shared_ptr<S> s;
  operator bool() const { return (bool)s; }
  bool sync() { if (!s) return false; if (s->buf.empty()) return true; if (s->bad || !card_io()) { s->bad = true; return false; } std::lock_guard<std::mutex> l(card_mx); card_files[s->name] += s->buf; s->buf.clear(); return true; }
  size_t print(const String& x) { if (!s) return 0; s->buf += x.s; if (s->buf.size() > 512 && !sync()) return 0; return x.s.size(); }
  size_t println(const String& x) { return print(x) + print(String("\r\n")); }
  size_t write(const uint8_t* b, size_t n) { return print(String(std::string((const char*)b, n))); }
  void flush() { if (s) { sync(); card_io(); } }
  void close() { if (s) { sync(); s.reset(); } }
  size_t size() { std::lock_guard<std::mutex> l(card_mx); return s ? card_files[s->name].size() + s->buf.size() : 0; }
  size_t position() { return s ? s->pos : 0; }
  bool seek(size_t p) { if (s) s->pos = p; return true; }
  int available() { return s ? (int)(size() - s->pos) : 0; }
  int read(uint8_t* b, int n) { std::lock_guard<std::mutex> l(card_mx); auto& d = card_files[s->name]; int k = std::min<int>(n, d.size() - s->pos); memcpy(b, d.data() + s->pos, k); s->pos += k; return k; }
  String readStringUntil(char c) { std::string o; uint8_t b; while (available() > 0 && read(&b, 1) == 1 && b != c) o += (char)b; return String(o); }
  FileStub openNextFile() { return FileStub(); }
  bool isDirectory() { return false; }
  const char* name() { return s ? s->name.c_str() : ""; }
};
using File = FileStub;
struct SDStub {
  bool begin(int) { card_mounted = !card_dead; if (card_dead) std::this_thread::sleep_for(std::chrono::milliseconds(300)); return card_mounted; }
  bool begin(int, SPIStub&, int) { return begin(0); }
  void end() { card_mounted = false; }
  bool exists(const String& p) { if (!card_io()) return false; std::lock_guard<std::mutex> l(card_mx); return p.s == "/logs" || card_files.count(p.s); }
  bool mkdir(const char*) { return true; }
  bool remove(const String& p) { std::lock_guard<std::mutex> l(card_mx); return card_files.erase(p.s) > 0; }
  File open(const String& p, const char* m = FILE_READ) {
    if (!card_io()) return File();
    std::lock_guard<std::mutex> l(card_mx); if (*m == 'r' && !card_files.count(p.s)) return File();
    if (*m == 'w') card_files[p.s] = ""; File f; f.s = std::make_shared<FileStub::S>(); f.s->name = p.s; card_files[p.s]; return f; }
};
inline SDStub SD;
