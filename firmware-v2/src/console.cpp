// USB serial console + bench self-test (firmware v2, Dec 19 2026).
// Typed lines run the same commands as the phone (commands.cpp): bare ("status", "test bench") or v1 style
// ("cmd status"). The laptop's Claude uses this through COM6 at 115200 baud.
#include "box.h"
#include <Wire.h>
#include <SD.h>
#include <esp_task_wdt.h>
#include <esp_system.h>

namespace {
bool to_phone = false;
int pass_n = 0, fail_n = 0;
void verdict(bool ok, const String& s) { if (ok) pass_n++; else fail_n++; test_say(String(ok ? "PASS " : "FAIL ") + s); }
void info(const String& s) { test_say("info " + s); }
String v(float x, int d = 2) { return isnan(x) ? String("--") : String(x, d); }
}  // namespace

void test_to_phone(bool on) { to_phone = on; }
void test_say(const String& s) {
  Serial.println(s);
  if (to_phone) ble_evt("obd:" + s);
  esp_task_wdt_reset();
}

// Bench self-test: everything that works on laptop power alone. The OBD board needs the car's 12 V, so on the
// bench it is reported (info), not failed.
bool test_bench() {
  pass_n = fail_n = 0;
  test_say("=== BENCH SELF-TEST ===");
  info(String("free heap ") + (ESP.getFreeHeap() / 1024) + " KB, PSRAM " + (ESP.getPsramSize() / 1024) + " KB, up " + (millis() / 1000) + " s, last start reason code " + (int)esp_reset_reason());

  // I2C: who answers on the Qwiic chain (GPIO8 SDA, GPIO9 SCL).
  String found;
  bool a48 = false, a49 = false, g = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      char b[6]; snprintf(b, sizeof b, "0x%02X ", a); found += b;
      if (a == 0x48) a48 = true;
      if (a == 0x49) a49 = true;
      if (a == 0x6A || a == 0x6B) g = true;
    }
  }
  info("I2C devices answering: " + (found.length() ? found : String("none")));
  verdict(a48, "ADC 1 at 0x48 (fuel, oil, wideband tap, key-on 12 V)" + String(a48 ? "" : ": not answering, check the Qwiic cable"));
  verdict(a49, "ADC 2 at 0x49 (fuel pressure, 5 V rail)" + String(a49 ? "" : ": not answering, check the Qwiic cable / address jumper"));
  verdict(g, "G sensor at 0x6B/0x6A" + String(g ? "" : ": not answering, check its Qwiic cable"));

  // ADC: every input, pin volts and what that means after the divider.
  float r[2][4]; analog_read_all(r);
  if (a48) info("ADC1 pins: A0 " + v(r[0][0], 3) + " V (fuel sender " + v(r[0][0] * DIV_FUEL) + " V), A1 " + v(r[0][1], 3) + " V (oil " + v(r[0][1] * settings.oil_div) +
                " V), A2 " + v(r[0][2], 3) + " V (WB tap), A3 " + v(r[0][3], 3) + " V (key-on " + v(r[0][3] * DIV_VBAT, 1) + " V; floats on laptop power)");
  if (a49) {
    info("ADC2 pins: A0 " + v(r[1][0], 3) + " V (fuel pressure " + v(r[1][0] * DIV_SIGNAL) + " V), A1 " + v(r[1][1], 3) + " V (5 V rail " + v(r[1][1] * DIV_SIGNAL) +
         " V), A2 " + v(r[1][2], 3) + " V, A3 " + v(r[1][3], 3) + " V (spare)");
    float rail = r[1][1] * DIV_SIGNAL;
    if (rail > 4.5f && rail < 5.5f) verdict(true, "5 V rail " + v(rail) + " V");
    else info("5 V rail reads " + v(rail) + " V (needs the car's 12 V through the Pololu; on laptop power alone this can be off)");
  }

  // G sensor: one reading, about 1 g when still.
  float gv[3];
  if (imu_read_g(gv)) {
    float m = sqrtf(gv[0] * gv[0] + gv[1] * gv[1] + gv[2] * gv[2]);
    verdict(m > 0.85f && m < 1.15f, "G sensor reading x " + v(gv[0]) + " y " + v(gv[1]) + " z " + v(gv[2]) + " = " + v(m) + " g (1.00 expected sitting still)");
  } else if (g) verdict(false, "G sensor answers on I2C but the reading failed");

  // SD card (optional, only the logs need it): mounted, size, write + read back + delete a small file.
  if (!log_sd_ok()) info("no working SD card: the drive log isn't available, everything else works without it");
  else if (!log_card_lock(1500)) verdict(false, "SD card is stuck in a slow write (" + log_card_status() + "): check the card and its wires");
  else {
    info("SD card " + String((uint32_t)(SD.cardSize() / (1024 * 1024))) + " MB, " + String((uint32_t)(SD.usedBytes() / 1024)) + " KB used");
    const char* p = "/logs/selftest.txt";
    String w = "cobra box self-test " + String(millis());
    File f = SD.open(p, FILE_WRITE); bool wok = f && f.print(w) == w.length(); if (f) f.close();
    String back; f = SD.open(p, FILE_READ); if (f) { back = f.readString(); f.close(); }
    SD.remove(p);
    log_card_unlock();
    verdict(wok && back == w, "SD card write + read back" + String(wok && back == w ? "" : ": failed"));
    info("SD card: " + log_card_status());
  }

  // USB jack (QuarterHorse port): what the USB host has seen.
  String u = usb_report();
  int a = 0; while (a < (int)u.length()) { int b = u.indexOf('\n', a); if (b < 0) b = u.length(); info(u.substring(a, b)); a = b + 1; }
  verdict(u.startsWith("USB host: ESP_OK"), "USB host started on GPIO19/20");

  // Bluetooth
  info("Bluetooth: " + ble_status());

  // OBD adapter (needs the car's 12 V)
  info("OBD: " + obd_status() + " (the OBD board only runs on the car's 12 V; use test board / test car in the car)");

  test_say("RESULT: " + String(pass_n) + " passed, " + String(fail_n) + " failed");
  return fail_n == 0;
}

void console_loop() {
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      line.trim();
      if (line.length()) {
        String cmd = line.startsWith("cmd ") ? line.substring(4) : line;
        Serial.println("> " + cmd);
        if (cmd == "status") Serial.println(status_line());
        else cmd_handle(cmd, false);
      }
      line = "";
    } else if (line.length() < 120) line += c;
  }
}
