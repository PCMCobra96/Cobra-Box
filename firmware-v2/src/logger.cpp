// Drive logging to microSD. One CSV per drive (new file each power-up), 10 rows a second,
// 25 rows a second at wide open throttle. Opens straight into the tuner app or Excel.
// The phone's Start log / End log buttons also write the same rows to a separate, short
// log_NNNN.csv so the part you care about is one small file to send to the computer.
//
// v2.4: every write to the card happens in its own task (core 0, low priority). The main loop only builds the row
// and puts it in a 64 KB queue. Before, the main loop wrote the card itself, and each write to a card that has
// stopped answering (loose card or wire) waits 300-500 ms or more, over and over: the PCM readings fell from
// 30 a second to about 1 until the box was restarted. Now a bad card costs log rows, never PCM readings.
//
// v2.6: the card is optional. With no card, or one that cuts out, the phone is told once that the drive log isn't
// available, and everything else runs as normal. Only the card task ever looks for a card or waits on it.
#include "box.h"
#include <SPI.h>
#include <SD.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/message_buffer.h>
#include <esp_heap_caps.h>

namespace {
volatile bool sd_ok = false;
volatile bool looked = false, look_now = false;   // the first look for a card is done; look again without waiting 30 s (Start log)
#ifndef CARD_RETRY_MS
#define CARD_RETRY_MS 30000            // how often to look for a missing card (the simulator uses less)
#endif
constexpr int MAX_LOST = 3;           // a card that cuts out this many times is left alone until the next start or Start log
volatile int lost_n = 0;
File f, rd, clip;                    // f and clip: only touched while holding the card lock
String cur, clip_name;
uint32_t clip_t0 = 0;
const char* HEADER = "time_s,rpm,mph,gear,tp_pct,load_pct,maf_gs,spark_deg,afr,wb_v,oil_psi,ect_f,iat_f,"
  "stft1,ltft1,stft2,ltft2,o2b1_v,o2b2_v,fuel_gph,mpg_inst,fuel_gal,fuel_sender_v,vbat,fan_lo,fan_hi,ac,alerts,tune_slot,g_long,g_lat,gps_mph,lat,lon,gps_sats,clutch,fuel_psi,imrc_cmd,imrc_v,knock_all,knock_ctl,loop";
uint32_t last_row = 0, t0 = 0;

// ---- queue to the card task. First byte = kind: 'R' drive row, 'C' drive row + clip row,
// 'A' one line for another file ("path\nheader\nline"), 'N' the same with the drive file's name put in front of the line.
constexpr size_t QUEUE_BYTES = 64 * 1024, MSG_MAX = 900;
MessageBufferHandle_t q = nullptr; StaticMessageBuffer_t q_ctl;
SemaphoreHandle_t mx = nullptr;                              // the card lock
volatile uint32_t rows_dropped = 0, slow_ms = 0;             // rows that didn't fit, slowest card write so far
volatile uint8_t card_event = 0;                             // what log_loop tells the phone: 1 = card stopped answering, 2 = card is back, 3 = no card at start-up, 4 = given up on a card that keeps cutting out

// Holds the card lock for a scope. ok = false: the card task is stuck in a slow write, try again later.
struct Card {
  bool ok;
  explicit Card(uint32_t ms) { ok = mx && xSemaphoreTakeRecursive(mx, pdMS_TO_TICKS(ms)) == pdTRUE; }
  ~Card() { if (ok) xSemaphoreGiveRecursive(mx); }
};

void send(char kind, const String& body) {
  if (!q || !sd_ok) return;
  static char m[MSG_MAX];                                    // main loop only
  size_t n = min((size_t)body.length(), MSG_MAX - 1);
  m[0] = kind; memcpy(m + 1, body.c_str(), n);
  if (xMessageBufferSend(q, m, n + 1, 0) == 0) rows_dropped++;
}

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
// slower SPI clock. Called only by the card task, which looks again every 30 s (at once after Start log), so a
// reseated card is picked up without a restart. With no card in, one look can wait a second or more.
bool sd_try() {
  SD.end();
  bool k = SD.begin(PIN_SD_CS);
  if (!k) { SD.end(); k = SD.begin(PIN_SD_CS, SPI, 4000000); if (k) Serial.println("SD: found at the slow 4 MHz clock"); }
  if (k && !SD.exists("/logs")) SD.mkdir("/logs");
  sd_ok = k;
  return k;
}

namespace {
// Everything below runs in the card task, holding the card lock.
// Opens this power-up's drive_NNNN.csv the first time there is a row to write.
bool open_drive_file() {
  if (f) return true;
  cur = next_name();
  f = SD.open(cur, FILE_WRITE);
  if (!f) return false;
  f.println(HEADER);
  Serial.println("SD: logging this drive to " + cur);
  return true;
}

bool write_line(File& out, const char* line) { size_t n = strlen(line); return out.print(line) == n && out.print("\r\n") == 2; }

bool append_line(char* body, bool with_drive) {
  char* hdr = strchr(body, '\n'); if (!hdr) return true; *hdr++ = 0;
  char* line = strchr(hdr, '\n'); if (!line) return true; *line++ = 0;
  File s = SD.open(body, FILE_APPEND);
  if (!s) return false;
  if (s.size() == 0) write_line(s, hdr);
  bool k = !with_drive || s.print(cur + ",") == cur.length() + 1;
  k = write_line(s, line) && k;
  s.close();
  return k;
}

void card_lost() {
  sd_ok = false;
  if (f) f.close();
  if (clip) clip.close();
  if (rd) rd.close();
  f = File(); clip = File(); rd = File();
  vTaskDelay(1);
  SD.end();
  lost_n = lost_n + 1;
  card_event = lost_n >= MAX_LOST ? 4 : 1;                   // rows still in the queue are read and thrown away by card_task
}

void card_task(void*) {
  static char m[MSG_MAX + 1];
  uint32_t last_flush = 0, retry_ms; int bad = 0;
  { Card c(1000); if (!sd_try()) card_event = 3; }           // here and not at start-up: the box never waits for a card
  looked = true; retry_ms = millis();
  for (;;) {
    size_t n = xMessageBufferReceive(q, m, MSG_MAX, pdMS_TO_TICKS(200));
    vTaskDelay(1);                                           // core 0's idle task always gets a turn
    if (!sd_ok) {
      if (look_now || (lost_n < MAX_LOST && millis() - retry_ms > CARD_RETRY_MS)) {
        bool asked = look_now; look_now = false;
        Card c(1000);
        if (c.ok && !sd_ok) { if (sd_try()) card_event = 2; else if (asked) card_event = 3; }
        retry_ms = millis();
      }
      continue;
    }
    retry_ms = millis();
    Card c(5000);
    if (!c.ok) continue;
    uint32_t t = millis(); bool good = true;
    if (n) {
      m[n] = 0;
      if (m[0] == 'R' || m[0] == 'C') {
        good = open_drive_file() && write_line(f, m + 1);
        if (m[0] == 'C' && clip) good = write_line(clip, m + 1) && good;
      } else good = append_line(m + 1, m[0] == 'N');
    }
    // Flush every second, and right away if the ignition is dropping, so a key-off never loses the log.
    bool power_low = !isnan(live.vbat) && live.vbat < 9.0f;
    if (f && (millis() - last_flush > 1000 || (n && power_low))) { vTaskDelay(1); f.flush(); if (clip) { vTaskDelay(1); clip.flush(); } last_flush = millis(); }
    uint32_t took = millis() - t;
    if (took > slow_ms) slow_ms = took;
    // A good card takes 5-50 ms, now and then 200 ms. A write that fails, or 3 slow ones in a row, and then a card
    // that can't find its own folder = it stopped answering: let go of it and look for it again every 30 s.
    if (good && took < 280) { bad = 0; continue; }
    vTaskDelay(1);                                           // a dead card is waited for without a break: let core 0 breathe
    if (++bad >= (good ? 3 : 1) && !SD.exists("/logs")) { bad = 0; card_lost(); }
    else if (!good && bad >= 5) { bad = 0; card_lost(); }    // the card answers but this file can't be written any more: start over
  }
}
}  // namespace

void log_begin() {
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  mx = xSemaphoreCreateRecursiveMutex();
  uint8_t* store = (uint8_t*)heap_caps_malloc(QUEUE_BYTES + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (store) q = xMessageBufferCreateStatic(QUEUE_BYTES, store, &q_ctl);
  else q = xMessageBufferCreate(8 * 1024);
  // v2: the drive file is opened when the PCM first answers (no more header-only files from bench power-ups).
  if (q && mx) xTaskCreatePinnedToCore(card_task, "sdcard", 6144, nullptr, 1, nullptr, 0);
}

// The card, for the self-test and other files (same lock as the card task).
bool log_card_lock(uint32_t ms) { return mx && xSemaphoreTakeRecursive(mx, pdMS_TO_TICKS(ms)) == pdTRUE; }
void log_card_unlock() { xSemaphoreGiveRecursive(mx); }
String log_card_status() {
  if (!sd_ok) return looked ? "MISSING (drive log off)" : "MISSING (still looking)";
  // The phone page looks for "SD ok " or "SD MISSING " at the start of the status line.
  return "ok (slowest write " + String((uint32_t)slow_ms) + " ms" + (rows_dropped ? ", " + String((uint32_t)rows_dropped) + " rows lost" : String("")) + ")";
}

// Start log: opens log_NNNN.csv. Returns the file name, or "" if no card (the card task then looks for one right away).
String log_clip_start() {
  if (!sd_ok) { lost_n = 0; look_now = true; return ""; }
  Card c(1500);
  if (!c.ok || !sd_ok) return "";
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
  live.clip_on = false;
  if (!sd_ok) return "";
  // Let the last rows reach the card first (they are normally written within a few ms).
  for (uint32_t t = millis(); q && !xMessageBufferIsEmpty(q) && millis() - t < 500; ) delay(5);
  Card c(1500);
  if (!c.ok || !clip) return "";
  clip.close();
  return clip_name.substring(6);
}

float log_clip_secs() { return live.clip_on ? (millis() - clip_t0) / 1000.0f : 0; }

void log_loop() {
  if (card_event) {
    uint8_t e = card_event; card_event = 0;
    if (e == 2) { Serial.println("SD: card found"); ble_evt("msg:SD card found, the drive log is on"); }
    else {
      live.clip_on = false;
      const char* why = e == 3 ? "No SD card found" : e == 4 ? "The SD card keeps cutting out" : "The SD card stopped answering";
      Serial.println(String("SD: ") + why + ", drive log off");
      ble_evt(String("obd:") + why + ", so the drive log isn't available" + (e == 4 ? " until the next start" : "") + ". PCM readings still work");
    }
  }
  if (!sd_ok) return;
  uint32_t now = millis();
  uint32_t period = live.wot ? 40 : 100;
  if (now - last_row >= period && live.obd_ok_ms) {
    last_row = now;
    if (!t0) t0 = now;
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
    send(live.clip_on ? 'C' : 'R', r);
  }
}

// Upshifts and downshifts. Downshifts add the target RPM and the rev-match score.
void log_shift(bool up) {
  char l[160]; float t = (millis() - t0) / 1000.0f;
  if (up)
    snprintf(l, sizeof l, "%.1f,up,%d,%d,%.0f,%.1f,,", t, live.shift_from, live.shift_to, live.shift_rpm, live.shift_mph);
  else
    snprintf(l, sizeof l, "%.1f,down,%d,%d,%.0f,,%.0f,%.0f", t, live.ds_from, live.ds_to, live.ds_rpm, live.ds_target, live.ds_score);
  send('N', String("/logs/shifts.csv\ndrive,time_s,type,from_gear,to_gear,rpm,mph,target_rpm,match_score\n") + l);
}

void log_run() {
  const char* hdr = ("drive,time_s,quick,60ft,0_30,0_60,0_100,eighth_et,eighth_mph,quarter_et,quarter_mph,30_70,launch_rpm,clutch_slip_s,wheelspin_s,launch_min_rpm,launch_score,iat_f,ect_f,launch_peak_g,timed_by");
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  send('N', String("/logs/runs.csv\n") + hdr + "\n" + String((millis() - t0) / 1000.0f, 1) + "," + String(live.quick_run ? 1 : 0) + "," + v(live.t_60ft, 2) + "," + v(live.t_0_30, 2) + "," + v(live.t_0_60, 2) + "," +
            v(live.t_0_100, 2) + "," + v(live.t_eighth, 2) + "," + v(live.mph_eighth, 1) + "," + v(live.t_quarter, 2) + "," +
            v(live.mph_quarter, 1) + "," + v(live.t_30_70, 2) + "," +
            v(live.ln_rpm, 0) + "," + v(live.ln_slip, 2) + "," + v(live.ln_spin, 2) + "," + v(live.ln_min_rpm, 0) + "," + v(live.ln_score, 0) + "," + v(live.iat_f, 0) + "," + v(live.ect_f, 0) + "," + v(live.ln_peak_g, 2) + "," + (live.run_src == 2 ? "gps" : live.run_src == 1 ? "g_sensor_blend" : "pcm"));
}

void log_pull() {
  const char* hdr = ("drive,time_s,tune_slot,secs,rpm_lo,rpm_hi,afr_richest,afr_leanest,spark_lo,spark_hi,iat_max_f,oil_min_psi,upshifts,short_shifts,fuel_psi_min,fuel_psi_max");
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  // Upshifts in this pull, e.g. "1-2@6420/6500 2-3@5600/6500" (actual RPM / target RPM)
  String shifts;
  for (int i = 0; i < live.ps_n; i++) {
    if (i) shifts += ' ';
    shifts += String(live.ps_from[i]) + "-" + String(live.ps_from[i] + 1) + "@" + String(live.ps_rpm[i], 0) + "/" + String(live.ps_target[i], 0);
  }
  send('N', String("/logs/pulls.csv\n") + hdr + "\n" + String((millis() - t0) / 1000.0f, 1) + "," + String(settings.tune_slot) + "," + v(live.pull_secs, 1) + "," +
            v(live.pull_rpm_lo, 0) + "," + v(live.pull_rpm_hi, 0) + "," + v(live.pull_afr_rich, 2) + "," + v(live.pull_afr_lean, 2) + "," +
            v(live.pull_spk_lo, 1) + "," + v(live.pull_spk_hi, 1) + "," + v(live.pull_iat_hi, 0) + "," + v(live.pull_oil_lo, 0) + "," + shifts + "," + String(live.ps_short) + "," + v(live.pull_fp_lo, 1) + "," + v(live.pull_fp_hi, 1));
}

// Fill-ups, for the phone's fuel history. unix_time comes from the phone (the box has no clock).
void log_fill(uint32_t unix_time, float gal, float price, float miles, float mpg_pump, float mpg_box) {
  if (!sd_ok) { Serial.println("FILLS: no SD card, fill-up not saved to the card"); return; }
  auto v = [](float x, int d) { return isnan(x) ? String("") : String(x, d); };
  send('A', "/logs/fills.csv\nunix_time,gallons,price_per_gal,miles,mpg_pump,mpg_box_counted\n" +
            String(unix_time) + "," + v(gal, 3) + "," + v(price > 0 ? price : NAN, 3) + "," + v(miles, 1) + "," + v(mpg_pump, 2) + "," + v(mpg_box, 2));
}

String log_fill_rows(int max_rows) {
  String out;
  // A fill-up saved a moment ago may still be in the queue: give it half a second to reach the card.
  if (!sd_ok) return out;
  for (uint32_t t = millis(); q && !xMessageBufferIsEmpty(q) && millis() - t < 500; ) delay(5);
  Card c(1500);
  if (!c.ok || !sd_ok) return out;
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

String log_current_name() { if (!sd_ok) return ""; Card c(50); return c.ok ? cur : String(""); }
bool log_sd_ok() { return sd_ok; }

String log_list() {
  String out;
  if (!sd_ok) return out;
  Card c(1500);
  if (!c.ok || !sd_ok) return out;
  File dir = SD.open("/logs");
  for (File e = dir.openNextFile(); e; e = dir.openNextFile()) {
    if (!e.isDirectory()) { out += e.name(); out += ','; out += (uint32_t)e.size(); out += ';'; }
    e.close();
  }
  return out;
}

bool log_open_read(const String& name) {
  if (!sd_ok) return false;
  Card c(1500);
  if (!c.ok || !sd_ok || name.indexOf("..") >= 0) return false;
  if (f) f.flush();
  if (clip) clip.flush();
  if (rd) rd.close();
  rd = SD.open("/logs/" + name, FILE_READ);
  return (bool)rd;
}

int log_read_chunk(uint8_t* buf, int max) {
  if (!sd_ok) return 0;
  Card c(3000);
  if (!c.ok || !rd) return 0;
  int n = rd.read(buf, max);
  if (n <= 0) { rd.close(); return 0; }
  return n;
}

bool log_delete(const String& name) {
  if (!sd_ok) return false;
  Card c(1500);
  if (!c.ok || !sd_ok || name.indexOf("..") >= 0 || ("/logs/" + name) == cur || (live.clip_on && ("/logs/" + name) == clip_name)) return false;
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
  if (!sd_ok) { note = "no SD card, so there are no drive logs to read"; return false; }
  Card c(1500);
  if (!c.ok || !sd_ok) { note = "the SD card isn't answering"; return false; }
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
