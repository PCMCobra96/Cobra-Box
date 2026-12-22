#pragma once
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
typedef int BaseType_t; constexpr int pdTRUE = 1; typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define MALLOC_CAP_SPIRAM 1
struct Mtx { std::recursive_timed_mutex m; }; typedef Mtx* SemaphoreHandle_t;
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return new Mtx; }
inline int xSemaphoreTakeRecursive(SemaphoreHandle_t s, uint32_t ms) { return s->m.try_lock_for(std::chrono::milliseconds(ms)); }
inline void xSemaphoreGiveRecursive(SemaphoreHandle_t s) { s->m.unlock(); }
struct MBuf { std::mutex m; std::condition_variable c; std::deque<std::vector<char>> d; size_t used = 0, cap; };
typedef MBuf* MessageBufferHandle_t; struct StaticMessageBuffer_t {};
inline MessageBufferHandle_t xMessageBufferCreate(size_t n) { auto* b = new MBuf; b->cap = n; return b; }
inline MessageBufferHandle_t xMessageBufferCreateStatic(size_t n, uint8_t*, StaticMessageBuffer_t*) { return xMessageBufferCreate(n); }
inline size_t xMessageBufferSend(MessageBufferHandle_t b, const void* p, size_t n, int) { std::lock_guard<std::mutex> l(b->m); if (b->used + n + 4 > b->cap) return 0; b->d.emplace_back((const char*)p, (const char*)p + n); b->used += n + 4; b->c.notify_one(); return n; }
inline size_t xMessageBufferReceive(MessageBufferHandle_t b, void* p, size_t max, uint32_t ms) { std::unique_lock<std::mutex> l(b->m); if (!b->c.wait_for(l, std::chrono::milliseconds(ms), [&] { return !b->d.empty(); })) return 0; auto v = b->d.front(); b->d.pop_front(); b->used -= v.size() + 4; size_t n = std::min(max, v.size()); memcpy(p, v.data(), n); return n; }
inline int xMessageBufferIsEmpty(MessageBufferHandle_t b) { std::lock_guard<std::mutex> l(b->m); return b->d.empty(); }
inline void vTaskDelay(int t) { std::this_thread::sleep_for(std::chrono::milliseconds(t)); }
inline void xTaskCreatePinnedToCore(void (*f)(void*), const char*, int, void* a, int, void*, int) { std::thread(f, a).detach(); }
