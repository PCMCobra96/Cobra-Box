// Cobra Box firmware v2 (Dec 19 2026, v2.3 Dec 21): ESP32-S3 DevKitC-1 N8R8 under the dash.
// Reads the PCM over OBD-II (never writes to it) and from the QuarterHorse over USB, reads the fuel, oil and
// battery inputs, logs every drive to microSD and talks to the phone page over Bluetooth LE.
// Rewritten from scratch: the parts that talk to hardware (OBD, USB, Bluetooth, sensors, console) are new; the
// phone protocol and the feature math (fuel, mpg, timers, shift and launch scores, alerts) are kept as they were
// so the page (app v36) and the saved settings keep working.
#include "box.h"
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_heap_caps.h>

static const char* FW_VERSION = "v2.4 (Dec 21 2026)";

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

// One-line health check: boot, every 10 s on the USB serial monitor, and the phone's "status" command.
String status_line() {
  return String("SD ") + (log_sd_ok() ? "ok" : "MISSING") +
         " | ADC1 " + (analog_ok() ? "ok" : "MISSING") + " | ADC2 " + (analog2_ok() ? "ok" : "MISSING") +
         " | G " + (imu_ok() ? (imu_ready() ? "ok" : "learning") : "MISSING") +
         " | OBD " + obd_status() +
         " | QH " + qh_status() +
         " | BLE " + ble_status() +
         " | batt " + (isnan(live.vbat) ? String("--") : String(live.vbat, 1)) + " V" +
         " | fuel " + (isnan(live.fuel_v) ? String("--") : String(live.fuel_v, 2)) + " V" +
         " | oil " + (isnan(live.oil_psi) ? String("--") : String(live.oil_psi, 0)) + " psi (" + (isnan(live.oil_v) ? String("--") : String(live.oil_v, 2)) + " V)" +
         (settings.boost ? " | boost " + (isnan(live.boost_psi) ? String("no signal") : String(live.boost_psi, 1) + " psi") : String("")) +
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
  obd_loop();
  qh_loop();
  analog_loop();
  imu_loop();
  calc_loop();
  perf_loop();
  buzzer_loop();
  log_loop();
  ble_loop();
  console_loop();
  static uint32_t last_status = 0;
  if (millis() - last_status > 10000) { last_status = millis(); Serial.println(status_line()); }
}
