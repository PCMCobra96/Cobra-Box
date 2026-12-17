// Cobra phone box: ESP32-S3 DevKitC-1 under the dash.
// Reads the PCM over OBD-II (never writes to it), taps the fuel, oil pressure and wideband wires,
// logs every drive to microSD, runs the body relays, and talks to the phone over Bluetooth LE.
#include "box.h"
#include <esp_task_wdt.h>

// One-line health check, printed at boot and every 5 s on the USB serial monitor, and sent to
// the phone for the "status" command. Used for the bench test.
String status_line() {
  bool pcm = live.obd_ok_ms && millis() - live.obd_ok_ms < 2000;
  return String("SD ") + (log_sd_ok() ? "ok" : "MISSING") + " | ADC " + (analog_ok() ? "ok" : "MISSING") +
         " | G " + (imu_ok() ? (imu_ready() ? "ok" : "learning") : "MISSING") +
         " | fuel psi " + (analog2_ok() ? (isnan(live.fuel_psi) ? String("no signal") : String(live.fuel_psi, 1)) : String("ADC2 MISSING")) + " | GPS " + (gps_ok() ? (live.gps_fix ? String(live.gps_sats) + " sats" : String("searching")) : String("MISSING")) +
         " | clutch " + (live.clutch_ok ? (live.clutch_in ? "in" : "out") : "learning") + " | PCM " + (pcm ? "talking, " + obd_mode_text() : String("no reply")) + " | QH " + qh_status() + " | batt " + (isnan(live.vbat) ? String("--") : String(live.vbat, 1)) +
         " V | fuel " + (isnan(live.fuel_v) ? String("--") : String(live.fuel_v, 2)) + " V | oil " + (isnan(live.oil_psi) ? String("--") : String(live.oil_psi, 0)) +
         " psi | AFR " + (isnan(live.afr) ? String("--") : String(live.afr, 1));
}

void setup() {
  relays_begin();          // relays off before anything else
  Serial.begin(115200);
  settings_load();
  ble_begin();             // Bluetooth first: the phone can connect while the rest starts (SD, USB host, sensors)
  analog_begin();
  imu_begin();
  gps_begin();
  clutch_begin();
  obd_begin();
  qh_begin();
  log_begin();
  calc_begin();
  perf_begin();
  esp_task_wdt_init(5, true);   // reboot (relays drop off) if the loop ever hangs for 5 s
  esp_task_wdt_add(nullptr);
  Serial.println("Cobra Box started. " + status_line());
}

void loop() {
  esp_task_wdt_reset();
  relays_loop();
  obd_loop();
  qh_loop();
  analog_loop();
  imu_loop();
  gps_loop();
  clutch_loop();
  calc_loop();
  perf_loop();
  inputs_loop();
  buzzer_loop();
  log_loop();
  ble_loop();
  static uint32_t last_status = 0;
  if (millis() - last_status > 5000) { last_status = millis(); Serial.println(status_line()); }
}
