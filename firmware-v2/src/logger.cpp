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
  "stft1,ltft1,stft2,ltft2,o2b1_v,o2b2_v,fuel_gph,mpg_inst,fuel_gal,fuel_sender_v,vbat,fan_lo,fan_hi,ac,alerts,tune_slot,g_long,g_lat,gps_mph,lat,lon,gps_sats,clutch,fuel_psi,imrc_cmd,imrc_v,knock_all,knock_ctl,loop";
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

// The card has gone missing on some boots (loose fit or a slow card): if the normal start fails, try again at a
// slower SPI clock, and keep retrying every 30 s (and on Start log) so a reseated card is picked up without a restart.
void log_begin_retry();
bool sd_try() {
  SD.end();
  sd_ok = SD.begin(PIN_SD_CS);
  if (!sd_ok) { SD.end(); sd_ok = SD.begin(PIN_SD_CS, SPI, 4000000); if (sd_ok) Serial.println("SD: found at the slow 4 MHz clock"); }
  return sd_ok;
}

void log_begin() {
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!sd_try()) return;
  if (!SD.exists("/logs")) SD.mkdir("/logs");
  // v2: the drive file is opened when the PCM first answers (no more header-only files from bench power-ups).
}

// Opens this power-up's drive_NNNN.csv the first time there is a row to write.
bool open_drive_file() {
  if (f) return true;
  if (!sd_ok) return false;
  cur = next_name();
  f = SD.open(cur, FILE_WRITE);
  if (!f) return false;
  t0 = millis();
  f.println(HEADER);
  Serial.println("SD: logging this drive to " + cur);
  return true;
}

// Start log: opens log_NNNN.csv. Returns the file name, or "" if no card.
String log_clip_start() {
  if (!sd_ok) { log_begin_retry(); if (!sd_ok) return ""; }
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

void log_begin_retry() {
  if (sd_ok) return;
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!sd_try()) return;
  if (!SD.exists("/logs")) SD.mkdir("/logs");
  if (f) f.close();
  f = File(); cur = "";
  Serial.println("SD: card found again"); ble_evt("msg:SD card found, logging again");
}

void log_loop() {
  static uint32_t retry_ms = 0;
  if (!sd_ok && millis() - retry_ms > 30000) { retry_ms = millis(); log_begin_retry(); }
  if (!sd_ok) return;
  uint32_t now = millis();
  uint32_t period = live.wot ? 40 : 100;
  if (!f && !(live.obd_ok_ms && open_drive_file())) return;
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
    r += ','; if (live.knock_all >= 0) r += live.knock_all; r += ','; if (live.knock_ctl >= 0) r += live.knock_ctl;   // 8-bit counters, they wrap
    r += ','; if (live.fuel_loop >= 0) r += live.fuel_loop;   // 1 = closed loop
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

// ---- Fuel sender volts from the drive logs ("fuel from logs") ----
// Average fuel_sender_v over rows with the engine running (rpm > 400), skipping each file's first 60 s (the box's
// sender average starts from cold). Reads at most 256 KB per file (start of the oldest, end of the newest),
// feeding the watchdog, so it takes a few seconds at most.
#include <esp_task_wdt.h>
namespace {
int csv_col(const String& hdr, const char* name) {
  int col = 0, a = 0;
  while (a <= (int)hdr.length()) {
    int b = hdr.indexOf(',', a); if (b < 0) b = hdr.length();
    if (hdr.substring(a, b) == name) return col;
    col++; a = b + 1;
  }
  return -1;
}
String csv_field(const String& line, int col) {
  int a = 0;
  for (int i = 0; i < col; i++) { a = line.indexOf(',', a); if (a < 0) return ""; a++; }
  int b = line.indexOf(',', a); if (b < 0) b = line.length();
  return line.substring(a, b);
}
// from_end: average only the last 3 minutes of what was read
bool fuel_avg(const String& path, bool from_end, float& out) {
  File r = SD.open(path, FILE_READ);
  if (!r) return false;
  String hdr = r.readStringUntil('\n'); hdr.trim();
  int ct = csv_col(hdr, "time_s"), cr = csv_col(hdr, "rpm"), cf = csv_col(hdr, "fuel_sender_v");
  if (ct < 0 || cr < 0 || cf < 0) { r.close(); return false; }
  const uint32_t MAXB = 256 * 1024;
  if (from_end && r.size() > MAXB) { r.seek(r.size() - MAXB); r.readStringUntil('\n'); }
  uint32_t start = r.position();
  static float tv[2000]; static float vv[2000]; int n = 0;
  while (r.available() && r.position() - start < MAXB) {
    String ln = r.readStringUntil('\n');
    if ((n & 63) == 0) esp_task_wdt_reset();
    float t = csv_field(ln, ct).toFloat(), rpm = csv_field(ln, cr).toFloat();
    String fs = csv_field(ln, cf);
    if (t < 60 || rpm < 400 || !fs.length()) continue;
    float v = fs.toFloat(); if (v <= 0.05f || v > 12) continue;
    if (n < 2000) { tv[n] = t; vv[n] = v; n++; }
    else { memmove(tv, tv + 1, sizeof(float) * 1999); memmove(vv, vv + 1, sizeof(float) * 1999); tv[1999] = t; vv[1999] = v; }
  }
  r.close();
  if (n < 50) return false;
  double sum = 0; int k = 0;
  float tend = tv[n - 1];
  for (int i = 0; i < n; i++) if (!from_end || tv[i] >= tend - 180) { sum += vv[i]; k++; }
  if (k < 20) return false;
  out = sum / k;
  return true;
}
}  // namespace

bool log_fuel_scan(float& v_first, String& n_first, float& v_last, String& n_last, String& note) {
  if (!sd_ok) { note = "no SD card"; return false; }
  if (f) f.flush();
  int nums[200]; int n = 0;
  File dir = SD.open("/logs");
  for (File e = dir.openNextFile(); e && n < 200; e = dir.openNextFile()) {
    String nm = e.name(); int sl = nm.lastIndexOf('/'); if (sl >= 0) nm = nm.substring(sl + 1);
    if (!e.isDirectory() && nm.startsWith("drive_") && nm.endsWith(".csv") && e.size() > 20000) nums[n++] = nm.substring(6, 10).toInt();
    e.close();
  }
  if (!n) { note = "no drive logs with engine data on the card"; return false; }
  for (int i = 1; i < n; i++) { int x = nums[i], j = i - 1; while (j >= 0 && nums[j] > x) { nums[j + 1] = nums[j]; j--; } nums[j + 1] = x; }
  char p[32]; int i1 = -1, i2 = -1;
  for (int i = 0; i < n && i1 < 0; i++) { snprintf(p, sizeof p, "/logs/drive_%04d.csv", nums[i]); if (fuel_avg(p, false, v_first)) { i1 = i; n_first = p + 6; } }
  for (int i = n - 1; i > i1 && i2 < 0; i--) { snprintf(p, sizeof p, "/logs/drive_%04d.csv", nums[i]); if (fuel_avg(p, true, v_last)) { i2 = i; n_last = p + 6; } }
  if (i1 < 0) { note = "no log has a minute or more of engine running with a sender reading"; return false; }
  if (i2 < 0) { note = "only one usable drive log (" + n_first + "); drive once more and try again"; return false; }
  return true;
}
