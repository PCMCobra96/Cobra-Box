// Bluetooth LE link to the phone (firmware v2, Dec 19 2026). Same service, characteristics, pairing, frames and
// replies as v1, so the page (app v36) works unchanged. Commands now live in commands.cpp (shared with the laptop
// console). The body relay board is gone: frame B always says park 0, windows 0.
// Your phone's cellular internet stays on.
// Pairing needs the passkey in settings (default 196196, change it from the phone after first pairing).
//
// Service  c0b40000-...   characteristics:
//   LIVE  c0b40001  notify  JSON frames "A" (engine), "B" (fuel/body/fans/A/C), "C" (performance timer), "D" (alerts, last pull), "E" (shift/launch), "F" (short-shift report), about 2 per second each, plus "G" (G meter, GPS, clutch) 10 per second
//   CMD   c0b40002  write   text command (see commands.cpp)
//   EVT   c0b40003  notify  text replies: "ok:<cmd>", "err:<cmd>", "list:...", "msg:...", "file_end:<bytes>"
//   FILE  c0b40004  notify  raw chunks of a log file during a download
//
// The box is also a Bluetooth media remote (standard HID consumer control, like a steering-wheel
// remote). Once paired, iOS sends play/pause/next/previous to whatever is playing, YouTube Music
// included. The phone page's music buttons send "media play|next|prev" and the box presses the key.
// Because iOS reconnects paired remotes by itself, the box also shows up as a Bluetooth device
// that Shortcuts can use as an automation trigger (auto-open the page when you get in the car).
#include "box.h"
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <Preferences.h>
#include <esp_system.h>


namespace {
const char* SVC  = "c0b40000-6f3d-4b8e-9a51-1996c0b7a000";
const char* LIVE = "c0b40001-6f3d-4b8e-9a51-1996c0b7a000";
const char* CMD  = "c0b40002-6f3d-4b8e-9a51-1996c0b7a000";
const char* EVT  = "c0b40003-6f3d-4b8e-9a51-1996c0b7a000";
const char* FILEC= "c0b40004-6f3d-4b8e-9a51-1996c0b7a000";

NimBLECharacteristic *cLive, *cEvt, *cFile, *cMedia;
uint32_t media_release_at = 0;

// HID report map: one byte, bits = play/pause, next track, previous track, volume up, volume down.
const uint8_t MEDIA_MAP[] = {
  0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x01,   // Consumer control, report id 1
  0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x05,   // 5 one-bit buttons
  0x09, 0xCD, 0x09, 0xB5, 0x09, 0xB6, 0x09, 0xE9, 0x09, 0xEA,
  0x81, 0x02, 0x95, 0x03, 0x81, 0x01, 0xC0          // input, 3 bits padding, end
};

bool media_press(const String& what) {
  uint8_t bit = what == "play" ? 0x01 : what == "next" ? 0x02 : what == "prev" ? 0x04 :
                what == "volup" ? 0x08 : what == "voldn" ? 0x10 : 0;
  if (!bit || !cMedia) return false;
  cMedia->setValue(&bit, 1); cMedia->notify();
  media_release_at = millis() + 40;            // release in ble_loop, no blocking delay
  return true;
}
QueueHandle_t cmdq;
bool connected = false, downloading = false;
uint32_t last_live = 0, sent_bytes = 0;

struct CmdMsg { char s[64]; };
uint32_t dropped_cmds = 0;

// Bluefy's link: iOS often keeps the media-remote (HID) link as the first connection, with a small MTU,
// so data pieces are sized from the link that subscribed to LIVE, not from connection 0.
volatile uint16_t live_conn = 0xFFFF;
// Last time the phone page wrote anything (it says "hi" every 2 s). iOS keeps the box's link open on its own
// (media remote) and restores saved subscriptions, so without this the box kept blasting 30 data messages a
// second into a link no page was reading: the link backed up, and Bluefy's connect steps and button writes
// timed out ("Finding the box service / Reading the box / Sending took too long").
volatile uint32_t page_seen_ms = 0;
// Never run ahead of the phone (v2.8). G frames carry a number ("s"); page v49+ answers "hi <number>" with the last one it has
// read, about 4 times a second. More than AHEAD_MAX unread (0.6 s): nothing more is sent until it catches up, so a phone that slows
// down (heat) gets fewer readings instead of old ones. An older page only says "hi" and gets full speed as before.
constexpr uint16_t AHEAD_MAX = 12;
volatile bool page_acks = false;
volatile uint16_t ack_seq = 0; volatile uint32_t ack_ms = 0;
uint16_t g_seq = 0; uint32_t held_frames = 0;
volatile int live_chunk = 20;
void set_chunk(uint16_t h) {
  NimBLEServer* srv = NimBLEDevice::getServer();
  if (!srv || h == 0xFFFF) return;
  int c = constrain((int)srv->getPeerMTU(h) - 3, 20, 244);
  if (c != live_chunk) { live_chunk = c; Serial.printf("BLE: data pieces %d bytes (link %u)\n", c, h); }
}

// Ask for a 15-30 ms connection interval (iOS's fastest; its default is ~30-50 ms) and a 4 s supervision
// timeout, so frames and music button presses go out with less delay and a short dropout doesn't drop the link.
void fast_params(uint16_t h) {
  NimBLEServer* srv = NimBLEDevice::getServer();
  if (srv) srv->updateConnParams(h, 12, 24, 0, 400);
}

bool media_press(const String& what);

class ServerCB : public NimBLEServerCallbacks {
  // Ask the phone to pair (passkey) right away. iOS/Bluefy doesn't always start pairing on its own, and
  // without it the encrypted LIVE/EVT/FILE notifications never flow even though the link shows connected.
  void onConnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
    connected = true;
    Serial.printf("BLE: connect handle %u, %u links\n", desc->conn_handle, (unsigned)srv->getConnectedCount());
    // Connection speed-up waits until the link is encrypted: asking for new timing in the middle of pairing
    // can make iOS give up on the link (and then on the pairing).
    if (!desc->sec_state.encrypted) NimBLEDevice::startSecurity(desc->conn_handle);
    else fast_params(desc->conn_handle);
    NimBLEDevice::startAdvertising();   // iOS keeps the media-remote link open; keep advertising so Bluefy still finds the box
  }
  // Pairing / encryption result, for chasing "had to Forget it" reports in the serial log.
  void onAuthenticationComplete(ble_gap_conn_desc* desc) override {
    Serial.printf("BLE: security handle %u encrypted %d bonded %d authenticated %d, %d pairings saved\n", desc->conn_handle,
                  desc->sec_state.encrypted, desc->sec_state.bonded, desc->sec_state.authenticated, NimBLEDevice::getNumBonds());
    if (!desc->sec_state.encrypted) ble_evt("obd:BLE: pairing failed on the box side (phone may need Forget)");
    else fast_params(desc->conn_handle);
  }
  void onMTUChange(uint16_t, ble_gap_conn_desc* desc) override { if (desc->conn_handle == live_conn) set_chunk(live_conn); }
  void onDisconnect(NimBLEServer* srv, ble_gap_conn_desc* desc) override {
    connected = srv->getConnectedCount() > 0;
    Serial.printf("BLE: disconnect handle %u%s, %u links left\n", desc->conn_handle, desc->conn_handle == live_conn ? " (phone page)" : "", (unsigned)srv->getConnectedCount());
    // Only the phone page's link matters here: iOS's media-remote link can drop on its own.
    if (desc->conn_handle == live_conn) { downloading = false; live_conn = 0xFFFF; live_chunk = 20; page_seen_ms = 0; page_acks = false; }
    NimBLEDevice::startAdvertising();
  }
};

class LiveCB : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, ble_gap_conn_desc* desc, uint16_t sub) override {
    if (sub) { page_acks = false; live_conn = desc->conn_handle; set_chunk(live_conn); }
  }
};

class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    std::string v = c->getValue();
    page_seen_ms = millis();
    if (v == "hi") return;                 // page keepalive: nothing else to do
    if (v.rfind("hi ", 0) == 0) { ack_seq = (uint16_t)atoi(v.c_str() + 3); ack_ms = millis(); page_acks = true; return; }
    // Music buttons go straight out from here instead of waiting for the main loop.
    if (v.rfind("media ", 0) == 0) { media_press(String(v.c_str() + 6)); return; }
    CmdMsg m{};
    strncpy(m.s, v.c_str(), sizeof(m.s) - 1);
    if (xQueueSend(cmdq, &m, 0) != pdTRUE) dropped_cmds++;
  }
};

String n(float v, int d) { return isnan(v) ? String("null") : String(v, d); }

// setValue(const char*) would send the pointer itself (4 bytes), not the text: always pass bytes + length.
void evt(const String& s) {
  if (s.startsWith("obd:")) { /* already on the serial log */ } else Serial.println("EVT " + s);
  if (!cEvt) return;
  cEvt->setValue((const uint8_t*)s.c_str(), s.length()); cEvt->notify();
}

// Send one JSON frame on LIVE, split into pieces that fit the link (iPhone links often carry ~182 bytes).
// The page joins pieces: a piece starting with '{' starts a frame, the frame ends at the closing '}'.
void live_send(const char* p, int len) {
  int chunk = live_chunk;
  for (int off = 0; off < len; off += chunk) {
    cLive->setValue((const uint8_t*)p + off, min(chunk, len - off));
    cLive->notify();
  }
}
void live_send(const String& s) { live_send(s.c_str(), s.length()); }

// Number for a frame into a small buffer ("null" when unknown), no heap use.
const char* nb(char* b, float v, int d) { if (isnan(v)) strcpy(b, "null"); else dtostrf(v, 1, d, b); return b; }

// G meter frame, 10 times a second so the dot (and the phone's shift light) moves smoothly. i: 0 no sensor, 1 learning forward, 2 ready.
void send_g() {
  // Sent 20 times a second, so it is built in a fixed buffer instead of String pieces (keeps the heap steady on long drives).
  static char out[320];
  char a[5][16], b[5][16];
  int ts = gps_good() ? 2 : (!isnan(live.fused_mph) && millis() - live.fused_ms < 100) ? 1 : 0;
  // Only G, RPM and MPH change fast: the rest (sensor state, peaks, GPS, clutch) goes once a second.
  static uint8_t gn = 0;
  g_seq++;
  if (gn++ % 20 != 0) {
    int len = snprintf(out, sizeof(out), "{\"f\":\"G\",\"x\":%s,\"y\":%s,\"r\":%s,\"m\":%s,\"s\":%u}",
      nb(a[0], live.g_lat, 2), nb(a[1], live.g_long, 2), nb(b[0], live.rpm, 0), nb(b[1], live.mph, 1), (unsigned)g_seq);
    live_send(out, min(len, (int)sizeof(out) - 1));
    return;
  }
  int len = snprintf(out, sizeof(out),
    "{\"f\":\"G\",\"i\":%d,\"x\":%s,\"y\":%s,\"am\":%s,\"bm\":%s,\"lm\":%s,\"r\":%s,\"m\":%s,"
    "\"gp\":%d,\"gs\":%d,\"gm\":%s,\"cl\":%d,\"rg\":%d,\"ts\":%d,\"s\":%u}",
    imu_ok() ? (imu_ready() ? 2 : 1) : 0, nb(a[0], live.g_lat, 2), nb(a[1], live.g_long, 2),
    nb(a[2], live.g_acc_max, 2), nb(a[3], live.g_brk_max, 2), nb(a[4], live.g_lat_max, 2),
    nb(b[0], live.rpm, 0), nb(b[1], live.mph, 1),                     // r: RPM again, so the shift light moves smoothly
    gps_ok() ? (live.gps_fix ? 2 : 1) : 0, (int)live.gps_sats, nb(b[2], gps_good() ? live.gps_mph : NAN, 1),
    live.clutch_ok ? (live.clutch_in ? 1 : 0) : -1, live.run_gps ? 1 : 0, ts, (unsigned)g_seq);
  live_send(out, min(len, (int)sizeof(out) - 1));
}

void send_frame(int frame) {
  String s; s.reserve(700);
  if (frame == 5) {
    // F: upshifts in the last full-throttle pull ("from,rpm,target;...") and the shift targets for 1st-4th
    String sh;
    for (int i = 0; i < live.ps_n; i++) {
      if (i) sh += ';';
      sh += String(live.ps_from[i]) + "," + String(live.ps_rpm[i], 0) + "," + String(live.ps_target[i], 0);
    }
    s = "{\"f\":\"F\",\"pn\":" + String(live.pull_count) + ",\"sh\":\"" + sh + "\",\"ss\":" + String(live.ps_short) +
        ",\"tg\":\"" + String(shift_target(1), 0) + "," + String(shift_target(2), 0) + "," + String(shift_target(3), 0) + "," + String(shift_target(4), 0) + "\"}";
  } else if (frame == 4) {
    // E: last downshift rev match, last launch, Start-log status
    s = "{\"f\":\"E\",\"df\":" + String(live.ds_from) + ",\"dt\":" + String(live.ds_to) + ",\"dr\":" + n(live.ds_rpm, 0) +
        ",\"dg\":" + n(live.ds_target, 0) + ",\"ds\":" + n(live.ds_score, 0) + ",\"da\":" + n(live.ds_avg, 0) + ",\"dn\":" + String(live.ds_count) +
        ",\"t6\":" + n(live.t_60ft, 2) + ",\"lr\":" + n(live.ln_rpm, 0) + ",\"ls\":" + n(live.ln_slip, 2) + ",\"lw\":" + n(live.ln_spin, 2) +
        ",\"lm\":" + n(live.ln_min_rpm, 0) + ",\"lpg\":" + n(live.ln_peak_g, 2) + ",\"lsc\":" + n(live.ln_score, 0) + ",\"lt\":" + String(live.ln_tip) +
        ",\"q\":" + String(live.quick_run ? 1 : 0) + ",\"lg\":" + String(live.clip_on ? 1 : 0) + ",\"lgs\":" + n(log_clip_secs(), 0) + "}";
  } else if (frame == 3) {
    s = "{\"f\":\"D\",\"al\":" + String(live.alerts) + ",\"slot\":" + String(settings.tune_slot) + ",\"pn\":" + String(live.pull_count) +
        ",\"ps\":" + n(live.pull_secs, 1) + ",\"r0\":" + n(live.pull_rpm_lo, 0) + ",\"r1\":" + n(live.pull_rpm_hi, 0) +
        ",\"a0\":" + n(live.pull_afr_rich, 1) + ",\"a1\":" + n(live.pull_afr_lean, 1) + ",\"s0\":" + n(live.pull_spk_lo, 1) +
        ",\"s1\":" + n(live.pull_spk_hi, 1) + ",\"ih\":" + n(live.pull_iat_hi, 0) + ",\"ol\":" + n(live.pull_oil_lo, 0) + ",\"f0\":" + n(live.pull_fp_lo, 1) + ",\"f1\":" + n(live.pull_fp_hi, 1) +
        // IMRC: ic command, iv volts, ip position (0 closed, 1 open, 2 between), ifl faults, io/im opens/misses this drive, ir RPM it last opened, id memory reads working
        ",\"ic\":" + String(live.imrc_cmd) + ",\"iv\":" + n(live.imrc_v, 2) + ",\"ip\":" + String(live.imrc_pos) + ",\"ifl\":" + String(live.imrc_fault) +
        ",\"io\":" + String(live.imrc_opens) + ",\"im\":" + String(live.imrc_misses) + ",\"ir\":" + n(live.imrc_open_rpm, 0) +
        ",\"id\":" + String(live.imrc_dmr_ok ? 1 : 0) + ",\"it\":" + n(live.imrc_timer_s, 1) +
        // Misfires: mc per cylinder 1-8 since the box started, mn firings the PCM checked, my cylinder misfiring now (0 none)
        ",\"mn\":" + String(live.mis_checked) + ",\"my\":" + String(live.mis_cyl) + ",\"mc\":\"";
    for (int i = 0; i < 8; i++) { if (i) s += ','; s += String(live.mis_total[i]); }
    s += "\"}";
  } else if (frame == 2) {
    s = "{\"f\":\"C\",\"rs\":" + String(live.run_state) + ",\"el\":" + n(live.run_elapsed, 2) + ",\"ft\":" + n(live.run_feet, 0) +
        ",\"t30\":" + n(live.t_0_30, 2) + ",\"t60\":" + n(live.t_0_60, 2) + ",\"t100\":" + n(live.t_0_100, 2) +
        ",\"e8\":" + n(live.t_eighth, 2) + ",\"m8\":" + n(live.mph_eighth, 1) + ",\"e4\":" + n(live.t_quarter, 2) +
        ",\"m4\":" + n(live.mph_quarter, 1) + ",\"r37\":" + n(live.t_30_70, 2) + "}";
  } else if (frame == 0) {
    s = "{\"f\":\"A\",\"rpm\":" + n(live.rpm, 0) + ",\"mph\":" + n(live.mph, 1) + ",\"g\":" + String(live.gear_shown) +
        ",\"tp\":" + n(live.tp_pct, 0) + ",\"afr\":" + n(live.afr, 2) + ",\"oil\":" + n(live.oil_psi, 0) + ",\"fp\":" + n(live.fuel_psi, 1) +
        ",\"spk\":" + n(live.spark_deg, 1) + ",\"ect\":" + n(live.ect_f, 0) + ",\"iat\":" + n(live.iat_f, 0) + ",\"eg\":" + String(live.eco_gear) +
        ",\"ov\":" + n(live.oil_v, 2) + ",\"obd\":" + String(live.obd_ok_ms && millis() - live.obd_ok_ms < 2000 ? 1 : 0);
    // Slow-changing status fields ride along only once a second (every 10th A frame): about 40% less to send.
    static uint8_t slow_n = 0;
    if (slow_n++ % 10 == 0) s = s +
        // oh: PCM readings per second, om: 0 polling / 1 streaming, qh: QuarterHorse 0 none / 1 connected / 2 logging, qn: samples in its log
        ",\"oh\":" + String(live.obd_hz) + ",\"om\":" + String(obd_mode()) + ",\"qh\":" + String(qh_logging() ? 2 : (live.qh_ms && millis() - live.qh_ms < 2000) ? 1 : 0) +
        ",\"qn\":" + String(live.qh_samples) + ",\"as\":" + String(live.afr_src) + ",\"ka\":" + String(live.knock_all) + ",\"kc\":" + String(live.knock_ctl) + ",\"od\":" + String(settings.oil_div, 1) + ",\"os\":" + String(settings.obd_safe ? 1 : 0) + ",\"of\":0" + ",\"rr\":" + String((int)esp_reset_reason()) + ",\"up\":" + String(millis() / 1000) + ",\"t\":" + String(millis());   // t: ms since start, so the page can tell how old its data is
    s += "}";
  } else {
    s = "{\"f\":\"B\",\"mpg\":" + n(live.mpg_inst, 1) + ",\"trip\":" + n(live.mpg_trip, 1) + ",\"mi\":" + n(live.trip_miles, 1) +
        ",\"gal\":" + n(live.fuel_gal, 1) + ",\"fv\":" + n(live.fuel_v, 2) + ",\"ff\":" + n(live.fuel_fast, 2) + ",\"vb\":" + n(live.vbat, 1) +
        ",\"sf\":" + String(live.shift_from) + ",\"st\":" + String(live.shift_to) + ",\"sr\":" + n(live.shift_rpm, 0) +
        ",\"sn\":" + String(live.shift_count) + ",\"park\":0,\"wl\":0,\"wr\":0" +
        ",\"flo\":" + String(live.fan_lo ? 1 : 0) + ",\"fhi\":" + String(live.fan_hi ? 1 : 0) + ",\"ac\":" + String(live.ac ? 1 : 0) +
        ",\"tm\":" + n(live.mpg_tank, 1) + ",\"ma\":" + n(settings.mpg_avg, 1) + ",\"rg\":" + n(live.range_mi, 0) +
        ",\"tc\":" + n(live.trip_cost, 2) + ",\"mf\":" + n(settings.miles_since_fill, 0) + ",\"pr\":" + n(settings.last_price, 2) +
        // odo: box odometer; os: odometer has been set; ol: miles left until the oil change (negative = overdue); oi: interval
        ",\"odo\":" + String(settings.odo_mi, 1) + ",\"os\":" + String(settings.odo_set ? 1 : 0) +
        ",\"ol\":" + String(settings.oil_interval_mi - (settings.odo_mi - settings.oil_at_mi), 0) + ",\"oi\":" + String(settings.oil_interval_mi, 0) + "}";
  }
  live_send(s);
}

void pump_download() {
  // 4 pieces every 16 ms, gated by time instead of delay(), so OBD and QuarterHorse reads never wait on a download.
  static uint32_t last = 0;
  if (millis() - last < 16) return;
  last = millis();
  int chunk = live_chunk;
  static uint8_t buf[244];
  for (int i = 0; i < 4 && downloading; i++) {
    int got = log_read_chunk(buf, chunk);
    if (got <= 0) { downloading = false; evt("file_end:" + String(sent_bytes)); return; }
    cFile->setValue(buf, got);
    cFile->notify();
    sent_bytes += got;
  }
}
}  // namespace

void ble_pump_inner(NimBLEServer* srv);
void ble_pump();
// Box messages sent while no phone page is reading (at start-up: which OBD adapter it found, USB devices) are
// kept and sent once a page starts reading, so they reach the app's list instead of being lost.
struct Kept { uint32_t ms; char s[180]; };
static Kept kept[8]; static int kept_n = 0, kept_head = 0;
static portMUX_TYPE kept_mux = portMUX_INITIALIZER_UNLOCKED;
static bool page_reading() { uint32_t p = page_seen_ms; return p && (int32_t)(millis() - p) < 6000; }
void ble_evt(const String& s) {
  // The PCM-silent line repeats every 10 s on its own; keeping it would push the start-up lines out.
  if (s.startsWith("obd:") && !page_reading() && s.indexOf("PCM not answering") < 0 && s.indexOf("PCM answering") < 0) {
    uint32_t now = millis();
    portENTER_CRITICAL(&kept_mux);
    Kept& k = kept[kept_head]; k.ms = now; strncpy(k.s, s.c_str() + 4, sizeof(k.s) - 1); k.s[sizeof(k.s) - 1] = 0;
    kept_head = (kept_head + 1) % 8; if (kept_n < 8) kept_n++;
    portEXIT_CRITICAL(&kept_mux);
  }
  if (cEvt) evt(s);
}
// Called while a page reads: sends the kept messages, oldest first, one every 150 ms.
static void replay_kept() {
  static uint32_t last = 0;
  if (!kept_n || millis() - last < 150) return;
  last = millis();
  Kept k;
  portENTER_CRITICAL(&kept_mux);
  int i = (kept_head - kept_n + 8) % 8; k = kept[i]; kept_n--;
  portEXIT_CRITICAL(&kept_mux);
  if (cEvt) evt("obd:(" + String((millis() - k.ms) / 1000) + " s ago, before the app connected) " + String(k.s));
}

void ble_begin() {
  cmdq = xQueueCreate(16, sizeof(CmdMsg));
  NimBLEDevice::init("Cobra Box");
  NimBLEDevice::setMTU(247);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);                  // full radio power: phone in a mount, box under the dash
  NimBLEDevice::setSecurityAuth(true, true, true);         // bonding, MITM, secure connections
  NimBLEDevice::setSecurityPasskey(settings.passkey);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);  // phone asks for the passkey
  // Swap identity keys when pairing. iPhones change their Bluetooth address every few minutes; without the
  // identity key the box can't tell it's the same phone, refuses the saved pairing, and iOS needs "Forget".
  NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  {
    // Pairings saved before this fix have no identity key and can never match again: clear them once.
    Preferences bp; bp.begin("ble", false);
    if (bp.getUChar("bondv", 0) < 2) { NimBLEDevice::deleteAllBonds(); bp.putUChar("bondv", 2); Serial.println("BLE: old pairings cleared (one time)"); }
    bp.end();
  }
  Serial.printf("BLE: %d pairings saved on the box\n", NimBLEDevice::getNumBonds());

  NimBLEServer* srv = NimBLEDevice::createServer();
  srv->setCallbacks(new ServerCB());
  NimBLEService* svc = srv->createService(SVC);
  cLive = svc->createCharacteristic(LIVE, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ_ENC);
  cLive->setCallbacks(new LiveCB());
  NimBLECharacteristic* cCmd = svc->createCharacteristic(CMD, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN);
  cCmd->setCallbacks(new CmdCB());
  cEvt = svc->createCharacteristic(EVT, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ_ENC);
  cFile = svc->createCharacteristic(FILEC, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ_ENC);
  svc->start();

  // Media remote
  NimBLEHIDDevice* hid = new NimBLEHIDDevice(srv);
  hid->manufacturer()->setValue("Cobra Box");
  hid->pnp(0x02, 0xe502, 0xa111, 0x0210);
  hid->hidInfo(0x00, 0x01);
  hid->reportMap((uint8_t*)MEDIA_MAP, sizeof(MEDIA_MAP));
  cMedia = hid->inputReport(1);
  hid->setBatteryLevel(100);
  hid->startServices();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(0x0180);                     // generic remote control
  adv->addServiceUUID(hid->hidService()->getUUID());
  adv->addServiceUUID(SVC);
  adv->setScanResponse(true);
  adv->setMinInterval(32);                        // advertise every 20-30 ms: the phone finds the box (and reconnects) faster
  adv->setMaxInterval(48);
  adv->start();
}

void ble_loop() {
  CmdMsg m;
  while (cmdq && xQueueReceive(cmdq, &m, 0) == pdTRUE) cmd_handle(String(m.s), true);
  ble_pump();
}

// Frames, music key release and downloads, without running commands (safe inside blocking OBD steps).
void ble_pump() {
  // Count live links instead of trusting one flag: iOS can hold its own link (media remote) next to
  // Bluefy's, and either one closing would otherwise stop the data to the page.
  if (!cLive) return;
  NimBLEServer* srv = NimBLEDevice::getServer();
  if (!srv || srv->getConnectedCount() == 0) return;
  static bool in_pump = false;   // never re-entered (a blocking OBD step inside a frame build)
  if (in_pump) return;
  in_pump = true;
  ble_pump_inner(srv);
  in_pump = false;
}
void ble_pump_inner(NimBLEServer* srv) {
  (void)srv;
  if (media_release_at && (int32_t)(millis() - media_release_at) >= 0) {
    uint8_t zero = 0; cMedia->setValue(&zero, 1); cMedia->notify(); media_release_at = 0;
  }
  if (downloading) pump_download();
  // Every 50 ms: G (20/s, has RPM + MPH), and every other time also frame A (5/s) or one of B-F (each once a second).
  static uint8_t tick = 0; static int other = 1;
  // No page reading: one G + one A frame a second, so the link stays clear for the page's connect steps.
  bool page_on = page_seen_ms && (int32_t)(millis() - page_seen_ms) < 6000;
  if (page_on) replay_kept();
  if (!page_on) {
    if (millis() - last_live >= 1000) { last_live = millis(); send_g(); send_frame(0); }
    return;
  }
  // Page behind: wait for it. If its answers stop coming altogether, keep a slow trickle (2 a second) so it can't stay stuck.
  if (page_acks && (uint16_t)(g_seq - ack_seq) >= AHEAD_MAX && millis() - last_live < (millis() - ack_ms > 2000 ? 500u : 0xFFFFFFFFu)) {
    static uint32_t held_ms = 0;
    if (millis() - held_ms >= 50) { held_ms = millis(); held_frames++; }
    return;
  }
  if (millis() - last_live >= 50) {
    last_live = millis(); tick++;
    send_g();
    // Frame A (engine values) 10 times a second, G (RPM/MPH/G) 20 times; the slow frames take turns 5 times a second.
    if (!(tick & 1)) send_frame(0);
    else if ((tick & 3) == 1) { send_frame(other); other = other % 5 + 1; }
  }
}

bool ble_page_on() { return page_seen_ms && (int32_t)(millis() - page_seen_ms) < 6000; }
bool ble_media(const String& what) { return media_press(what); }
void ble_download_start() { downloading = true; sent_bytes = 0; }

String ble_status() {
  NimBLEServer* srv = NimBLEDevice::getServer();
  int links = srv ? (int)srv->getConnectedCount() : 0;
  return String(links) + " link" + (links == 1 ? "" : "s") + (ble_page_on() ? ", page reading" : (links ? ", page not reading" : "")) +
         ", " + String(NimBLEDevice::getNumBonds()) + " pairing" + (NimBLEDevice::getNumBonds() == 1 ? "" : "s") +
         (held_frames ? ", waited " + String(held_frames / 20) + " s for a slow phone" : String("")) +
         (dropped_cmds ? ", " + String(dropped_cmds) + " commands dropped" : String(""));
}
