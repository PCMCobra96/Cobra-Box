// Runs the box's real logger.cpp on a PC (real clock, two threads) with a card that stops answering in the middle of a
// drive and comes back. Checks that the main loop is never held up and that the rows end up on the card.
#include "box.h"
#include <SPI.h>
#include <SD.h>
#include <algorithm>
#include <cstdarg>
#include <mutex>
uint32_t millis() { static auto t0 = std::chrono::steady_clock::now(); return 1 + std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(); }
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
ConsoleSerial Serial; size_t ConsoleSerial::write(uint8_t) { return 1; }
int Print::printf(const char* f, ...) { return 0; }
Live live; Settings settings; std::vector<std::string> phone;
void ble_evt(const String& s) { phone.push_back(s.s); }
int fails = 0; void check(bool ok, const char* w) { printf("  %s %s\n", ok ? "PASS" : "FAIL", w); if (!ok) fails++; }
bool phone_has(const char* s) { for (auto& p : phone) if (p.find(s) != std::string::npos) return true; return false; }
uint32_t run(uint32_t ms) { uint32_t end = millis() + ms, worst = 0; while (millis() < end) { live.obd_ok_ms = millis(); uint32_t t = millis(); log_loop(); worst = std::max(worst, millis() - t); delay(1); } return worst; }
int lines(const char* n) { std::lock_guard<std::mutex> l(card_mx); int k = 0; for (char c : card_files[n]) k += c == '\n'; return k; }
int main(int argc, char**) {
  live.rpm = 830; live.vbat = 13.7f;
  if (argc > 1) {                                            // second run: started with no card in
    printf("5. Started with no card\n"); card_dead = true;
    uint32_t t = millis(); log_begin(); t = millis() - t; uint32_t w = run(CARD_RETRY_MS + 5000);
    check(t < 20 && w < 20, "start-up and the main loop never wait for a card");
    check(phone.size() == 1 && phone_has("obd:No SD card found, so the drive log isn't available. PCM readings still work"), "phone told once, in plain words");
    check(log_card_status() == "MISSING (drive log off)", "Box status says the drive log is off");
    t = millis(); String a = log_list(), b = log_fill_rows(10), c = log_clip_start(), d = log_current_name(); log_shift(true); log_run(); log_fill(1, 10, 5, 200, 20, 21);
    check(millis() - t < 20 && a == "" && b == "" && c == "" && d == "", "lists, Start log and fill-ups don't wait either");
    card_dead = false; w = run(3000);
    check(log_sd_ok() && w < 20 && lines("/logs/drive_0001.csv") > 5, "a card pushed in later is found and logs");
    printf(fails ? "\nSOME FAILED: %d\n" : "\nALL PASSED: %d failed\n", fails); fflush(stdout); _Exit(fails ? 1 : 0);
  }
  printf("1. Good card, 5 s\n");
  log_begin(); uint32_t w = run(5000); delay(300);
  printf("  rows %d, longest log_loop %u ms\n", lines("/logs/drive_0001.csv") - 1, w);
  check(lines("/logs/drive_0001.csv") >= 38, "about 10 rows a second on the card");
  {
    std::lock_guard<std::mutex> l(card_mx); const std::string& d = card_files["/logs/drive_0001.csv"];
    size_t e = d.find('\n'); std::string head = d.substr(0, e), row = d.substr(e + 1, d.find('\n', e + 1) - e - 1);
    auto commas = [](const std::string& t) { return std::count(t.begin(), t.end(), ','); };
    check(head.find(",knock_all,knock_ctl,loop") != std::string::npos && commas(head) == commas(row), "knock and loop columns are there, every row matches the header");
  }
  check(log_card_status().indexOf("ok (slowest write") == 0, "Box status keeps the words the phone page looks for");
  String c = log_clip_start(); run(1500); log_shift(true); log_run(); log_fill(1, 10, 5, 200, 20, 21); String c2 = log_clip_stop();
  check(c == "log_0001.csv" && c2 == c && lines("/logs/log_0001.csv") >= 12, "Start log / End log file has its rows");
  check(log_fill_rows(10).indexOf("1,10.000,5.000") == 0, "a fill-up can be read back right away");
  { std::lock_guard<std::mutex> l(card_mx); check(card_files["/logs/shifts.csv"].find("/logs/drive_0001.csv,") != std::string::npos && card_files["/logs/runs.csv"].find("\n/logs/drive_0001.csv,") != std::string::npos, "shift and run lines carry the drive's name"); }
  printf("2. The card stops answering for 10 s\n");
  card_dead = true; w = run(10000);
  printf("  longest log_loop %u ms, card waits %d, card seen as ok: %d\n", w, (int)card_waits, log_sd_ok());
  check(w < 20, "the main loop was never held up");
  check(!log_sd_ok() && phone_has("SD card stopped answering"), "phone told the card stopped answering");
  check(card_waits < 25, "the box stops trying instead of waiting on every write");
  check(log_list() == "" && log_open_read("drive_0001.csv") == false, "the log list just comes back empty");
  printf("3. The card answers again (looked for every %d s here, 30 s in the box)\n", CARD_RETRY_MS / 1000);
  card_dead = false; w = run(CARD_RETRY_MS + 3000); delay(300);
  check(log_sd_ok() && phone_has("SD card found, the drive log is on"), "found again by itself, phone told");
  check(lines("/logs/drive_0002.csv") > 5 && w < 20, "a new drive file is being written, loop still free");
  printf("4. The card keeps cutting out\n");
  w = 0; for (int i = 0; i < 2; i++) { card_dead = true; w = std::max(w, run(4000)); card_dead = false; w = std::max(w, run(CARD_RETRY_MS + 2000)); }
  check(phone_has("SD card keeps cutting out, so the drive log isn't available until the next start. PCM readings still work"), "third time: phone told the drive log is off");
  size_t told = phone.size(); int waits = card_waits; w = std::max(w, run(CARD_RETRY_MS + 2000));
  check(!log_sd_ok() && phone.size() == told && card_waits == waits, "left alone after that, no more messages");
  check(w < 20, "the main loop was never held up");
  uint32_t t = millis(); String st = log_clip_start(); t = millis() - t; w = run(2000);
  check(st == "" && t < 5 && log_sd_ok(), "Start log looks for the card again right away without holding up the loop");
  printf(fails ? "\nSOME FAILED: %d\n" : "\nALL PASSED: %d failed\n", fails); fflush(stdout); _Exit(fails ? 1 : 0);
}
