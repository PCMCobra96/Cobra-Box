// Cobra Box firmware v2 (Dec 19 2026, v2.4 Dec 22): ESP32-S3 DevKitC-1 N8R8 under the dash.
// Reads the PCM over OBD-II (never writes to it) and from the QuarterHorse over USB, reads the fuel, oil and
// battery inputs, logs every drive to microSD and talks to the phone page over Bluetooth LE.
// Rewritten from scratch: the parts that talk to hardware (OBD, USB, Bluetooth, sensors, console) are new; the
// phone protocol and the feature math (fuel, mpg, timers, shift and launch scores, alerts) are kept as they were
// so the page (app v36) and the saved settings keep working.
#include "box.h"
#include <Wire.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_heap_caps.h>

static const char* FW_VERSION = "v2.5 (Dec 22 2026)";

// ---- clock: the phone sends "time <unix> <minutes east of UTC>" when it connects (the box has no clock) ----
namespace { int64_t clock_base = 0; uint32_t clock_ms = 0; int clock_tz = 0; }
void clock_set(uint32_t unix_s, int tz_min) { clock_base = unix_s; clock_ms = millis(); clock_tz = tz_min; }
bool clock_ok() { return clock_base > 1700000000; }
time_t clock_now() { return (time_t)(clock_base + (millis() - clock_ms) / 1000 + clock_tz * 60); }   // local time

const char* reset_reason_text(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "reset pin";
    case ESP_RST_SW: return "restart command";
    case ESP_RST_PANIC: return "CRASH (panic)";
    case ESP_RST_INT_WDT: return "CRASH (interrupt watchdog)";
    case ESP_RST_TASK_WDT: return "HANG (task watchdog)";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT: return "BROWNOUT (power dipped)";
    case ESP_RST_SDIO: return "SDIO";
    default: return "unknown";
  }
}

// ---- hold-up watch (v2.4). The main loop has to come around every few ms or the PCM readings slow down: one PCM
// answer needs two passes. Each part is timed; the longest one of the last 10 s is in the status line, and the phone
// is told which part it was when passes keep taking over 150 ms.
namespace {
const char* slow_part = ""; uint32_t slow_part_ms = 0, held = 0, last_max = 0; const char* last_part = "";
uint32_t watch_ms = 0, watch_told = 0;
template <class F> uint32_t timed(const char* name, F fn) {
  uint32_t t = millis(); fn(); t = millis() - t;
  if (t > slow_part_ms) { slow_part_ms = t; slow_part = name; }
  if (t > 150) held++;
  return t;
}
void watch_window() {
  uint32_t now = millis();
  if (now - watch_ms < 10000) return;
  watch_ms = now; last_max = slow_part_ms; last_part = slow_part;
  // Commands and self-tests (Bluetooth, console) may take a second or two now and then: only repeats count.
  if (held >= 5 && (!watch_told || now - watch_told > 60000)) {
    watch_told = now;
    ble_evt("obd:The box itself is being held up by the " + String(last_part) + " (" + String(last_max) + " ms at a time, " + String(held) + " times in 10 s). That slows the PCM readings");
  }
  slow_part_ms = 0; held = 0; slow_part = "";
}
// The sensor boards share one I2C bus. A loose Qwiic cable can jam it, and then every read waits 50 ms or more. Three slow
// passes in a row: leave the sensors alone for 3 s, restart the bus, try again.
uint32_t i2c_hold = 0; int i2c_slow = 0;
void sensors_loop() {
  if (i2c_hold) {
    if ((int32_t)(millis() - i2c_hold) < 0) return;
    i2c_hold = 0; Wire.end(); Wire.begin(PIN_SDA, PIN_SCL);
  }
  uint32_t t = timed("sensor boards (I2C)", [] { analog_loop(); imu_loop(); });
  if (t < 45) { i2c_slow = 0; return; }
  if (++i2c_slow < 3) return;
  i2c_slow = 0; i2c_hold = millis() + 3000; if (!i2c_hold) i2c_hold = 1;
  static uint32_t told = 0;
  if (!told || millis() - told > 60000) { told = millis(); ble_evt("obd:The sensor boards (oil, fuel, G) aren't answering in time: check the Qwiic cables. The PCM readings keep going"); }
}
}  // namespace

// One-line health check: boot, every 10 s on the USB serial monitor, and the phone's "status" command.
String status_line() {
  return String("SD ") + (log_sd_ok() ? "ok" : "MISSING") +
         " | ADC1 " + (analog_ok() ? "ok" : "MISSING") + " | ADC2 " + (analog2_ok() ? "ok" : "MISSING") +
         " | slowest pass " + String(last_max) + " ms" + (last_max > 20 ? " (" + String(last_part) + ")" : String("")) +
         " | " + log_card_status() +
         " | G " + (imu_ok() ? (imu_ready() ? "ok" : "learning") : "MISSING") +
         " | OBD " + obd_status() +
         " | QH " + qh_status() +
         " | BLE " + ble_status() +
         " | batt " + (isnan(live.vbat) ? String("--") : String(live.vbat, 1)) + " V" +
         " | fuel " + (isnan(live.fuel_v) ? String("--") : String(live.fuel_v, 2)) + " V" +
         " | oil " + (isnan(live.oil_psi) ? String("--") : String(live.oil_psi, 0)) + " psi (" + (isnan(live.oil_v) ? String("--") : String(live.oil_v, 2)) + " V)" +
         " | AFR " + (isnan(live.afr) ? String("--") : String(live.afr, 1));
}

void setup() {
  Serial.begin(115200);
  delay(50);
  esp_chip_info_t ci; esp_chip_info(&ci);
  Serial.println();
  Serial.printf("=== Cobra Box firmware %s ===\n", FW_VERSION);
  Serial.printf("Started because: %s\n", reset_reason_text(esp_reset_reason()));
  Serial.printf("Chip: ESP32-S3 rev %d, %d cores | PSRAM %u KB | free heap %u KB | flash %u MB\n", ci.revision, ci.cores,
                (unsigned)(ESP.getPsramSize() / 1024), (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)));
  Serial.println("Type \"help\" for commands and self-tests.");
  settings_load();
  uint32_t uo = usb_diag_opt();   // USB jack test options ("usb opt N"), 0 normally
  if (uo & 1) qh_begin();         // test: USB host before Bluetooth
  ble_begin();             // Bluetooth first: the phone can connect while the rest starts
  analog_begin();          // also starts I2C
  imu_begin();
  obd_begin();             // finds the adapter from the main loop (no wait here)
  if (!(uo & 1)) qh_begin();      // USB host
  log_begin();
  calc_begin();
  perf_begin();
  esp_task_wdt_init(8, true);   // restart if the main loop ever hangs for 8 s (boot reason then says HANG)
  esp_task_wdt_add(nullptr);
  Serial.println("Started. " + status_line());
}

void loop() {
  esp_task_wdt_reset();
  timed("OBD link", obd_loop);
  timed("USB jack", qh_loop);
  sensors_loop();
  timed("trip and fuel math", [] { calc_loop(); perf_loop(); buzzer_loop(); });
  timed("SD card", log_loop);
  timed("Bluetooth", ble_loop);
  timed("console", console_loop);
  watch_window();
  static uint32_t last_status = 0;
  if (millis() - last_status > 10000) { last_status = millis(); Serial.println(status_line()); }
}
