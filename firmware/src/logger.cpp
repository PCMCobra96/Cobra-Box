// Drive logging to microSD. One CSV per drive (new file each power-up), 10 rows a second,
// 25 rows a second at wide open throttle. Opens straight into the tuner app or Excel.
// The phone's Start log / End log buttons also write the same rows to a separate, short
// log_NNNN.csv so the part you care about is one small file to send to the computer.
#include "box.h"
#include <SPI.h>
#include <SD.h>

namespace {
bool sd_ok = false;
File f, rd, clip;
String cur, clip_name;
uint32_t clip_t0 = 0;
const char* HEADER = "time_s,rpm,mph,gear,tp_pct,load_pct,maf_gs,spark_deg,afr,wb_v,oil_psi,ect_f,iat_f,"
  "stft1,ltft1,stft2,ltft2,o2b1_v,o2b2_v,fuel_gph,mpg_inst,fuel_gal,fuel_sender_v,vbat,fan_lo,fan_hi,ac,alerts,tune_slot,g_long,g_lat,gps_mph,lat,lon,gps_sats,clutch,fuel_psi,imrc_cmd,imrc_v";
uint32_t last_row = 0, last_flush = 0, t0 = 0;

String fmt(float v, int d = 1) { return isnan(v) ? String("") : String(v, d); }

String next_name(const char* stem = "drive") {
  for (int i = 1; i < 10000; i++) {
    char n[32]; snprintf(n, sizeof n, "/logs/%s_%04d.csv", stem, i);
    if (!SD.exists(n)) return String(n);
  }
  return String("/logs/") + stem + "_overflow.csv";
}
}  // namespace

void log_begin() {
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  sd_ok = SD.begin(PIN_SD_CS);
  if (!sd_ok) return;
  if (!SD.exists("/logs")) SD.mkdir("/logs");
  cur = next_name();
  f = SD.open(cur, FILE_WRITE);
  t0 = millis();
  f.println(HEADER);
}

// Start log: opens log_NNNN.csv. Returns the file name, or "" if no card.
String log_clip_start() {
  if (!sd_ok) return "";
  if (clip) clip.close();
  clip_name = next_name("log");
  clip = SD.open(clip_name, FILE_WRITE);
  if (!clip) return "";
  clip.println(HEADER);
  clip_t0 = millis();
  live.clip_on = true;
  return clip_name.substring(6);   // without "/logs/"
}

// End log: closes it and returns its name so the phone can offer to send it.
String log_clip_stop() {
  if (!clip) { live.clip_on = false; return ""; }
  clip.close(); live.clip_on = false;
  return clip_name.substring(6);
}

float log_clip_secs() { return live.clip_on ? (millis() - clip_t0) / 1000.0f : 0; }

void log_loop() {
  if (!sd_ok || !f) return;
  uint32_t now = millis();
  uint32_t period = live.wot ? 40 : 100;
  if (now - last_row >= period && live.obd_ok_ms) {
    last_row = now;
    String r;
    r.reserve(200);
    r += String((now - t0) / 1000.0f, 2); r += ',';
    r += fmt(live.rpm, 0); r += ','; r += fmt(live.mph); r += ','; r += live.gear; r += ',';
    r += fmt(live.tp_pct); r += ','; r += fmt(live.load_pct); r += ','; r += fmt(live.maf_gs, 2); r += ',';
    r += fmt(live.spark_deg); r += ','; r += fmt(live.afr, 2); r += ','; r += fmt(live.wb_v, 3); r += ',';
    r += fmt(live.oil_psi); r += ','; r += fmt(live.ect_f, 0); r += ','; r += fmt(live.iat_f, 0); r += ',';
    r += fmt(live.stft1); r += ','; r += fmt(live.ltft1); r += ','; r += fmt(live.stft2); r += ','; r += fmt(live.ltft2); r += ',';
    r += fmt(live.o2b1, 3); r += ','; r += fmt(live.o2b2, 3); r += ',';
    r += fmt(live.fuel_gph, 2); r += ','; r += fmt(live.mpg_inst); r += ','; r += fmt(live.fuel_gal, 2); r += ',';
    r += fmt(live.fuel_v, 3); r += ','; r += fmt(live.vbat, 2); r += ',';
    r += live.fan_lo ? '1' : '0'; r += ','; r += live.fan_hi ? '1' : '0'; r += ','; r += live.ac ? '1' : '0'; r += ','; r += (int)live.alerts; r += ','; r += settings.tune_slot; r += ',';
    r += fmt(live.g_long, 2); r += ','; r += fmt(live.g_lat, 2); r += ',';
    if (live.gps_fix) { r += fmt(live.gps_mph); r += ','; r += String(live.gps_lat, 6); r += ','; r += String(live.gps_lon, 6); }
    else if (live.phone_loc_ms && now - live.phone_loc_ms < 5000) { r += ','; r += String(live.gps_lat, 6); r += ','; r += String(live.gps_lon, 6); }   // phone location
    else r += ",,";
    r += ','; r += live.gps_sats; r += ','; r += live.clutch_ok ? (live.clutch_in ? '1' : '0') : ' ';
    r += ','; r += fmt(live.fuel_psi, 1);
    r += ','; if (live.imrc_cmd >= 0) r += live.imrc_cmd; r += ','; r += fmt(live.imrc_v, 2);
    f.println(r);
    if (clip) clip.println(r);
  }
  // Flush every second, and right away if the ignition is dropping, so a key-off never loses the log.
  bool power_low = !isnan(live.vbat) && live.vbat < 9.0f;
  if (now - last_flush > 1000 || power_low) { last_flush = now; f.flush(); if (clip) clip.flush(); }
}

// Upshifts and downshifts. Downshifts add the target RPM and the rev-match score.
void log_shift(bool up) {
  if (!sd_ok) return;
  File s = SD.open("/logs/shifts.csv", FILE_APPEND);
  if (!s) return;
  if (s.size() == 0) s.println("drive,time_s,type,from_gear,to_gear,rpm,mph,target_rpm,match_score");
  if (up)
    s.printf("%s,%.1f,up,%d,%d,%.0f,%.1f,,\n", cur.c_str(), (millis() - t0) / 1000.0f,
             live.shift_from, live.shift_to, live.shift_rpm, live.shift_mph);
  else
    s.printf("%s,%.1f,down,%d,%d,%.0f,,%.0f,%.0f\n", cur.c_str(), (millis() - t0) / 1000.0f,
             live.ds_from, live.ds_to, live.ds_rpm, live.ds_target, live.ds_score);
  s.close();
}

void log_run() {
  if (!sd_ok) return;
  File s = SD.open("/logs/runs.csv", FILE_APPEND);
  if (!s) return;
  if (s.size() == 0) s.println("drive,time_s,quick,60ft,0_30,0_60,0_100,eighth_et,eighth_mph,quarter_et,quarter_mph,30_70,launch_rpm,clutch_slip_s,wheelspin_s,launch_min_rpm,launch_score,iat_f,ect_f,launch_peak_g,timed_by");
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  s.println(cur + "," + String((millis() - t0) / 1000.0f, 1) + "," + String(live.quick_run ? 1 : 0) + "," + v(live.t_60ft, 2) + "," + v(live.t_0_30, 2) + "," + v(live.t_0_60, 2) + "," +
            v(live.t_0_100, 2) + "," + v(live.t_eighth, 2) + "," + v(live.mph_eighth, 1) + "," + v(live.t_quarter, 2) + "," +
            v(live.mph_quarter, 1) + "," + v(live.t_30_70, 2) + "," +
            v(live.ln_rpm, 0) + "," + v(live.ln_slip, 2) + "," + v(live.ln_spin, 2) + "," + v(live.ln_min_rpm, 0) + "," + v(live.ln_score, 0) + "," + v(live.iat_f, 0) + "," + v(live.ect_f, 0) + "," + v(live.ln_peak_g, 2) + "," + (live.run_src == 2 ? "gps" : live.run_src == 1 ? "g_sensor_blend" : "pcm"));
  s.close();
}

void log_pull() {
  if (!sd_ok) return;
  File s = SD.open("/logs/pulls.csv", FILE_APPEND);
  if (!s) return;
  if (s.size() == 0) s.println("drive,time_s,tune_slot,secs,rpm_lo,rpm_hi,afr_richest,afr_leanest,spark_lo,spark_hi,iat_max_f,oil_min_psi,upshifts,short_shifts,fuel_psi_min,fuel_psi_max");
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  // Upshifts in this pull, e.g. "1-2@6420/6500 2-3@5600/6500" (actual RPM / target RPM)
  String shifts;
  for (int i = 0; i < live.ps_n; i++) {
    if (i) shifts += ' ';
    shifts += String(live.ps_from[i]) + "-" + String(live.ps_from[i] + 1) + "@" + String(live.ps_rpm[i], 0) + "/" + String(live.ps_target[i], 0);
  }
  s.println(cur + "," + String((millis() - t0) / 1000.0f, 1) + "," + String(settings.tune_slot) + "," + v(live.pull_secs, 1) + "," +
            v(live.pull_rpm_lo, 0) + "," + v(live.pull_rpm_hi, 0) + "," + v(live.pull_afr_rich, 2) + "," + v(live.pull_afr_lean, 2) + "," +
            v(live.pull_spk_lo, 1) + "," + v(live.pull_spk_hi, 1) + "," + v(live.pull_iat_hi, 0) + "," + v(live.pull_oil_lo, 0) + "," + shifts + "," + String(live.ps_short) + "," + v(live.pull_fp_lo, 1) + "," + v(live.pull_fp_hi, 1));
  s.close();
}

// Fill-ups, for the phone's fuel history. unix_time comes from the phone (the box has no clock).
void log_fill(uint32_t unix_time, float gal, float price, float miles, float mpg_pump, float mpg_box) {
  if (!sd_ok) return;
  bool fresh = !SD.exists("/logs/fills.csv");
  File s = SD.open("/logs/fills.csv", FILE_APPEND);
  if (!s) { Serial.println("FILLS: could not open /logs/fills.csv"); return; }
  if (fresh || s.size() == 0) s.println("unix_time,gallons,price_per_gal,miles,mpg_pump,mpg_box_counted");
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  size_t w = s.println(String(unix_time) + "," + v(gal, 3) + "," + v(price > 0 ? price : NAN, 3) + "," + v(miles, 1) + "," + v(mpg_pump, 2) + "," + v(mpg_box, 2));
  s.flush(); Serial.printf("FILLS: wrote %u bytes, file now %u bytes\n", (unsigned)w, (unsigned)s.size());
  s.close();
}

String log_fill_rows(int max_rows) {
  String out;
  if (!sd_ok) return out;
  File s = SD.open("/logs/fills.csv", FILE_READ);
  if (!s) { Serial.println("FILLS: no /logs/fills.csv"); return out; }
  Serial.printf("FILLS: reading %u bytes\n", (unsigned)s.size());
  // Keep the last max_rows lines (the file stays small: one line per tank).
  String rows[12]; int n = 0;
  if (max_rows > 12) max_rows = 12;
  while (s.available()) {
    String line = s.readStringUntil('\n'); line.trim();
    if (!line.length() || !isdigit((unsigned char)line[0])) continue;   // header / blank
    rows[n % max_rows] = line; n++;
  }
  s.close();
  int start = n > max_rows ? n - max_rows : 0;
  for (int i = start; i < n; i++) { out += rows[i % max_rows]; out += '\n'; }
  return out;
}

String log_current_name() { return cur; }
bool log_sd_ok() { return sd_ok; }

String log_list() {
  String out;
  if (!sd_ok) return out;
  File dir = SD.open("/logs");
  for (File e = dir.openNextFile(); e; e = dir.openNextFile()) {
    if (!e.isDirectory()) { out += e.name(); out += ','; out += (uint32_t)e.size(); out += ';'; }
    e.close();
  }
  return out;
}

bool log_open_read(const String& name) {
  if (!sd_ok || name.indexOf("..") >= 0) return false;
  if (f) f.flush();
  if (clip) clip.flush();
  if (rd) rd.close();
  rd = SD.open("/logs/" + name, FILE_READ);
  return (bool)rd;
}

int log_read_chunk(uint8_t* buf, int max) {
  if (!rd) return 0;
  int n = rd.read(buf, max);
  if (n <= 0) { rd.close(); return 0; }
  return n;
}

bool log_delete(const String& name) {
  if (!sd_ok || name.indexOf("..") >= 0 || ("/logs/" + name) == cur || (live.clip_on && ("/logs/" + name) == clip_name)) return false;
  return SD.remove("/logs/" + name);
}
