// Bluetooth LE link to the phone. Your phone's cellular internet stays on.
// Pairing needs the passkey in settings (default 196196, change it from the phone after first pairing).
//
// Service  c0b40000-...   characteristics:
//   LIVE  c0b40001  notify  JSON frames "A" (engine), "B" (fuel/body/fans/A/C), "C" (performance timer), "D" (alerts, last pull), "E" (shift/launch), "F" (short-shift report), about 2 per second each, plus "G" (G meter, GPS, clutch) 10 per second
//   CMD   c0b40002  write   text command (see handle())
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

bool relays_park_on();
int relays_win_pct(int i);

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

// Bluefy's link: iOS often keeps the media-remote (HID) link as the first connection, with a small MTU,
// so data pieces are sized from the link that subscribed to LIVE, not from connection 0.
volatile uint16_t live_conn = 0xFFFF;
// Last time the phone page wrote anything (it says "hi" every 2 s). iOS keeps the box's link open on its own
// (media remote) and restores saved subscriptions, so without this the box kept blasting 30 data messages a
// second into a link no page was reading: the link backed up, and Bluefy's connect steps and button writes
// timed out ("Finding the box service / Reading the box / Sending took too long").
volatile uint32_t page_seen_ms = 0;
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
    if (desc->conn_handle == live_conn) { downloading = false; live_conn = 0xFFFF; live_chunk = 20; page_seen_ms = 0; }
    relays_command("allstop");               // never leave a window moving without the phone
    NimBLEDevice::startAdvertising();
  }
};

class LiveCB : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, ble_gap_conn_desc* desc, uint16_t sub) override {
    if (sub) { live_conn = desc->conn_handle; set_chunk(live_conn); }
  }
};

class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    std::string v = c->getValue();
    page_seen_ms = millis();
    if (v == "hi") return;                 // page keepalive: nothing else to do
    // Music buttons go straight out from here instead of waiting for the main loop.
    if (v.rfind("media ", 0) == 0) { media_press(String(v.c_str() + 6)); return; }
    CmdMsg m{};
    strncpy(m.s, v.c_str(), sizeof(m.s) - 1);
    xQueueSend(cmdq, &m, 0);
  }
};

String n(float v, int d) { return isnan(v) ? String("null") : String(v, d); }

// setValue(const char*) would send the pointer itself (4 bytes), not the text: always pass bytes + length.
void evt(const String& s) {
  if (s.startsWith("obd:")) { /* already on the serial log */ } else Serial.println("EVT " + s);
  cEvt->setValue((const uint8_t*)s.c_str(), s.length()); cEvt->notify();
}

void handle(String cmd) {
  cmd.trim();
  if (cmd == "list") { evt("list:" + log_list()); return; }
  if (cmd.startsWith("get ")) {
    if (log_open_read(cmd.substring(4))) { downloading = true; sent_bytes = 0; evt("ok:" + cmd); }
    else evt("err:" + cmd);
    return;
  }
  if (cmd.startsWith("del ")) { evt((log_delete(cmd.substring(4)) ? "ok:" : "err:") + cmd); return; }
  if (cmd.startsWith("fill ")) {   // "fill <gallons> [price per gallon] [unix time from the phone]"
    String rest = cmd.substring(5); rest.trim();
    float gal = rest.toFloat(), price = NAN; uint32_t when = 0;
    int sp = rest.indexOf(' ');
    if (sp > 0) {
      String r2 = rest.substring(sp + 1); r2.trim(); price = r2.toFloat();
      int sp2 = r2.indexOf(' ');
      if (sp2 > 0) when = (uint32_t)strtoul(r2.substring(sp2 + 1).c_str(), nullptr, 10);
    }
    evt("msg:" + calc_fill_up(gal, price, when));
    return;
  }
  if (cmd == "fills") {           // fuel history: one event per tank, then fills_end
    String rows = log_fill_rows(10);
    int a = 0;
    while (a < (int)rows.length()) {
      int b = rows.indexOf('\n', a); if (b < 0) b = rows.length();
      if (b > a) evt("fill_row:" + rows.substring(a, b));
      a = b + 1;
    }
    evt("fills_end:" + String(settings.mpg_correction, 3));
    return;
  }
  if (cmd.startsWith("odo set ")) {      // set the box odometer to the dash reading
    double v = atof(cmd.substring(8).c_str());
    if (v >= 0 && v < 1000000) {
      double since = settings.odo_mi - settings.oil_at_mi;   // keep miles since the oil change
      settings.odo_mi = v; settings.oil_at_mi = v - (settings.odo_set ? since : 0); settings.odo_set = true;
      settings_save(); evt("msg:odometer set to " + String(v, 0));
    } else evt("err:odometer reading");
    return;
  }
  if (cmd == "oil done") { settings.oil_at_mi = settings.odo_mi; settings_save(); evt("msg:oil change logged at " + String(settings.odo_mi, 0) + " mi"); return; }
  if (cmd.startsWith("oil interval ")) {
    float v = cmd.substring(13).toFloat();
    if (v >= 250 && v <= 20000) { settings.oil_interval_mi = v; settings_save(); evt("msg:oil change every " + String(v, 0) + " mi"); }
    else evt("err:interval 250-20000 mi");
    return;
  }
  // "oil cal <psi>": what the oil gauge reads right now. One point keeps the sender's 0 psi voltage and fixes the
  // scale; a second point at least 15 psi away fits both. "oil cal reset" goes back to 0.5 V = 0, 4.5 V = 150 psi.
  if (cmd == "oil cal reset") { settings.oil_v0 = 0.5f; settings.oil_k = OIL_K_DEFAULT; settings.oil_cv = settings.oil_cp = NAN; settings_save(); evt("msg:Oil scale reset"); return; }
  if (cmd.startsWith("oil cal ")) {
    float p = cmd.substring(8).toFloat(), v = live.oil_v;
    if (isnan(v) || v < 0.3f || p < 0 || p > 150) { evt("err:No oil signal to match (or psi out of range)"); return; }
    String m;
    if (!isnan(settings.oil_cv) && fabsf(p - settings.oil_cp) >= 15.0f && fabsf(v - settings.oil_cv) > 0.1f) {
      settings.oil_k = (p - settings.oil_cp) / (v - settings.oil_cv); settings.oil_v0 = v - p / settings.oil_k;
      m = "Oil matched from 2 points";
    } else if (p >= 10.0f && v - settings.oil_v0 > 0.1f) {
      settings.oil_k = p / (v - settings.oil_v0);
      m = "Oil matched (rev it to a different pressure and match again to finish)";
    } else { evt("err:Match the oil at idle or above (10 psi or more)"); return; }
    settings.oil_cv = v; settings.oil_cp = p; settings_save();
    evt("msg:" + m + ": " + String(settings.oil_v0, 2) + " V = 0 psi, " + String(settings.oil_k, 1) + " psi per volt");
    return;
  }
  if (cmd.startsWith("oil div ")) { float d = cmd.substring(8).toFloat(); if (d >= 1 && d <= 4) { settings.oil_div = d; settings_save(); evt("msg:Oil input divider set to " + String(d, 1)); } return; }
  // "obd safe on|off": slow, plain polling (the way it ran before the fast link), for when the fast link won't talk.
  if (cmd.startsWith("obd safe ")) { settings.obd_safe = cmd.endsWith("on"); settings_save(); evt(String("msg:OBD safe mode ") + (settings.obd_safe ? "on" : "off") + ", restarting the box"); delay(300); ESP.restart(); return; }
  if (cmd == "alert test") { live.alert_test_until = millis() + 8000; evt("ok:alert test"); return; }
  // "fuel now <0-1>": what the dash gauge reads now. Sets the tank level, and two readings at least a
  // quarter tank apart teach the box the sender's empty and full voltages (no need to run the tank dry).
  if (cmd.startsWith("fuel now ")) {
    float f = constrain(cmd.substring(9).toFloat(), 0.0f, 1.0f), v = live.fuel_fast;
    settings.tank_gal_at_fill = f * TANK_GALLONS + settings.gal_used_since_fill;
    String m = "Tank set to " + n(f * TANK_GALLONS, 1) + " gal";
    // Only learn from a sender reading that looks real: steady (3 s spread under 0.15 V), off the rails.
    bool real = !isnan(v) && !isnan(live.fuel_noise) && live.fuel_noise < 0.15f && v > 0.1f && v < 11.5f;
    if (!isnan(v) && !real) m += ". Sender reading not steady (wire not connected?), not saved";
    if (real) {
      if (!isnan(settings.fp_v) && fabsf(f - settings.fp_f) >= 0.2f && fabsf(v - settings.fp_v) > 0.05f) {
        float b = (v - settings.fp_v) / (f - settings.fp_f);   // sender volts per full tank
        settings.fuel_v_empty = v - b * f; settings.fuel_v_full = settings.fuel_v_empty + b;
        m += ". Sender learned: " + n(settings.fuel_v_empty, 2) + " V empty, " + n(settings.fuel_v_full, 2) + " V full";
      } else m += ". Sender reading saved: set it again after the tank drops a quarter or more to finish";
      settings.fp_v = v; settings.fp_f = f;
    }
    settings_save(); evt("msg:" + m); return;
  }
  // "fuel from logs [full_frac] [now_frac]": the tank was full at the first good drive log and is at now_frac
  // (default 1 and 0.75) at the end of the newest one. Fits the sender's empty/full volts from those two readings.
  if (cmd.startsWith("fuel from logs")) {
    String r = cmd.substring(14); r.trim();
    float f1 = 1.0f, f2 = 0.75f;
    if (r.length()) { f1 = r.toFloat(); int sp = r.indexOf(' '); if (sp > 0) f2 = r.substring(sp + 1).toFloat(); }
    f1 = constrain(f1, 0.0f, 1.0f); f2 = constrain(f2, 0.0f, 1.0f);
    float v1, v2; String n1, n2, note;
    evt("msg:Reading the fuel sender from the drive logs...");
    if (!log_fuel_scan(v1, n1, v2, n2, note)) { evt("err:Fuel from logs: " + note); return; }
    String m = "Fuel logs: " + n1 + " " + n(v1, 3) + " V (tank " + n(f1 * 100, 0) + "%), " + n2 + " " + n(v2, 3) + " V (tank " + n(f2 * 100, 0) + "%)";
    Serial.println(m);
    if (fabsf(f1 - f2) < 0.1f || fabsf(v1 - v2) < 0.03f) { evt("err:" + m + ". The sender barely changed, so the gauge can't be fit from these (check the sender wire)"); return; }
    float b = (v1 - v2) / (f1 - f2);
    settings.fuel_v_empty = v2 - b * f2; settings.fuel_v_full = settings.fuel_v_empty + b;
    settings.fp_v = v2; settings.fp_f = f2;
    settings.tank_gal_at_fill = f2 * TANK_GALLONS + settings.gal_used_since_fill;
    settings_save();
    evt("msg:" + m + ". Sender set: " + n(settings.fuel_v_empty, 2) + " V empty, " + n(settings.fuel_v_full, 2) + " V full" + (b < 0 ? " (reads backwards: lower volts = more fuel)" : ""));
    return;
  }
  if (cmd == "fuel cal clear") { settings.fp_v = NAN; settings.fuel_v_empty = NAN; settings.fuel_v_full = NAN; settings_save(); evt("msg:Fuel sender learning cleared"); return; }
  if (cmd == "cal fuel empty") { settings.fuel_v_empty = live.fuel_v; settings_save(); evt("msg:empty = " + n(live.fuel_v, 3) + " V"); return; }
  if (cmd == "cal fuel full")  { settings.fuel_v_full = live.fuel_v;  settings_save(); evt("msg:full = " + n(live.fuel_v, 3) + " V"); return; }
  if (cmd.startsWith("wb ")) {   // "wb <slope> <offset>"  lambda = slope*V + offset
    int sp = cmd.indexOf(' ', 3);
    float sl = sp > 3 ? cmd.substring(3, sp).toFloat() : 0, of = sp > 3 ? cmd.substring(sp + 1).toFloat() : 0;
    if (sp < 0 || sl <= 0 || sl > 1 || of < -1 || of > 2) { evt("err:wideband transfer needs a slope (0-1) and an offset"); return; }
    settings.wb_slope = sl; settings.wb_offset = of;
    settings_save(); evt("msg:wideband transfer saved"); return;
  }
  if (cmd.startsWith("passkey ")) {
    uint32_t p = cmd.substring(8).toInt();
    if (p >= 100000 && p <= 999999) { settings.passkey = p; settings_save(); evt("msg:new passkey after restart"); }
    else evt("err:passkey must be 6 digits");
    return;
  }
  if (cmd.startsWith("slot ")) { String a = cmd.substring(5); a.trim(); if (!a.length() || !isdigit((unsigned char)a[0])) { evt("err:slot 0-7"); return; } int v = a.toInt(); if (v >= 0 && v <= 7) { settings.tune_slot = v; settings_save(); evt("msg:tune slot " + String(v)); } else evt("err:slot 0-7"); return; }
  if (cmd.startsWith("media ")) { evt((media_press(cmd.substring(6)) ? "ok:" : "err:") + cmd); return; }
  if (cmd == "status") { evt("msg:" + status_line()); return; }
  if (cmd.startsWith("time ")) {   // "time <unix> <minutes east of UTC>" from the page on connect (names the QH logs)
    String r = cmd.substring(5); int sp = r.indexOf(' ');
    clock_set((uint32_t)strtoul(r.c_str(), nullptr, 10), sp > 0 ? r.substring(sp + 1).toInt() : 0);
    return;   // quiet
  }
  if (cmd == "dtc") { evt(obd_dtc(false)); return; }
  if (cmd == "dtc clear") { evt(obd_dtc(true)); return; }
  if (cmd == "mark") { evt("mark:" + qh_mark()); return; }
  if (cmd == "obd scan") { obd_rescan(); evt("msg:OBD adapter speed scan started"); return; }
  if (cmd == "obd stream") { obd_stream_retry(); evt("msg:PCM streaming will be tried again"); return; }
  // "obd fast on|off": PCM streaming + one-header polling (experimental, for laptop testing); off = plain polling.
  if (cmd.startsWith("obd fast ")) { settings.obd_stream = cmd.endsWith("on"); obd_stream_retry(); settings_save(); evt(String("msg:Experimental PCM streaming ") + (settings.obd_stream ? "on" : "off") + ", restarting the box"); delay(300); ESP.restart(); return; }
  if (cmd.startsWith("qh ")) { evt("msg:" + qh_cmd(cmd.substring(3))); return; }   // qh start | qh stop | qh status
  if (cmd.startsWith("loc ")) {   // "loc <lat> <lon>" from the phone, about once a second: route in the log when there is no GPS board
    if (!live.gps_fix || millis() - live.gps_ms > 3000) {
      int sp = cmd.indexOf(' ', 4);
      live.gps_lat = cmd.substring(4, sp).toDouble(); live.gps_lon = cmd.substring(sp + 1).toDouble(); live.phone_loc_ms = millis();
    }
    return;   // quiet: no reply
  }
  if (cmd == "g zero") { evt("msg:" + imu_zero()); return; }
  if (cmd == "g reset") { live.g_acc_max = live.g_brk_max = live.g_lat_max = 0; evt("ok:g reset"); return; }
  if (cmd == "run arm") { perf_arm(); evt("ok:run arm"); return; }
  if (cmd == "log start") { String nm = log_clip_start(); evt(nm.length() ? "log_on:" + nm : String("err:no SD card")); return; }
  if (cmd == "log stop")  { String nm = log_clip_stop();  evt(nm.length() ? "log_off:" + nm : String("err:log stop")); return; }
  if (cmd == "trip reset") { live.trip_miles = 0; live.trip_gal = 0; live.mpg_trip = NAN; settings_save(); evt("msg:trip reset"); return; }
  bool ok = relays_command(cmd);
  if (!cmd.startsWith("win ") || !ok) evt((ok ? "ok:" : "err:") + cmd);   // window keepalives stay quiet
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
  if (gn++ % 20 != 0) {
    int len = snprintf(out, sizeof(out), "{\"f\":\"G\",\"x\":%s,\"y\":%s,\"r\":%s,\"m\":%s}",
      nb(a[0], live.g_lat, 2), nb(a[1], live.g_long, 2), nb(b[0], live.rpm, 0), nb(b[1], live.mph, 1));
    live_send(out, min(len, (int)sizeof(out) - 1));
    return;
  }
  int len = snprintf(out, sizeof(out),
    "{\"f\":\"G\",\"i\":%d,\"x\":%s,\"y\":%s,\"am\":%s,\"bm\":%s,\"lm\":%s,\"r\":%s,\"m\":%s,"
    "\"gp\":%d,\"gs\":%d,\"gm\":%s,\"cl\":%d,\"rg\":%d,\"ts\":%d}",
    imu_ok() ? (imu_ready() ? 2 : 1) : 0, nb(a[0], live.g_lat, 2), nb(a[1], live.g_long, 2),
    nb(a[2], live.g_acc_max, 2), nb(a[3], live.g_brk_max, 2), nb(a[4], live.g_lat_max, 2),
    nb(b[0], live.rpm, 0), nb(b[1], live.mph, 1),                     // r: RPM again, so the shift light moves smoothly
    gps_ok() ? (live.gps_fix ? 2 : 1) : 0, (int)live.gps_sats, nb(b[2], gps_good() ? live.gps_mph : NAN, 1),
    live.clutch_ok ? (live.clutch_in ? 1 : 0) : -1, live.run_gps ? 1 : 0, ts);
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
        ",\"id\":" + String(live.imrc_dmr_ok ? 1 : 0) + "}";
  } else if (frame == 2) {
    s = "{\"f\":\"C\",\"rs\":" + String(live.run_state) + ",\"el\":" + n(live.run_elapsed, 2) + ",\"ft\":" + n(live.run_feet, 0) +
        ",\"t30\":" + n(live.t_0_30, 2) + ",\"t60\":" + n(live.t_0_60, 2) + ",\"t100\":" + n(live.t_0_100, 2) +
        ",\"e8\":" + n(live.t_eighth, 2) + ",\"m8\":" + n(live.mph_eighth, 1) + ",\"e4\":" + n(live.t_quarter, 2) +
        ",\"m4\":" + n(live.mph_quarter, 1) + ",\"r37\":" + n(live.t_30_70, 2) + "}";
  } else if (frame == 0) {
    s = "{\"f\":\"A\",\"rpm\":" + n(live.rpm, 0) + ",\"mph\":" + n(live.mph, 1) + ",\"g\":" + String(live.gear) +
        ",\"tp\":" + n(live.tp_pct, 0) + ",\"afr\":" + n(live.afr, 2) + ",\"oil\":" + n(live.oil_psi, 0) + ",\"fp\":" + n(live.fuel_psi, 1) +
        ",\"spk\":" + n(live.spark_deg, 1) + ",\"ect\":" + n(live.ect_f, 0) + ",\"iat\":" + n(live.iat_f, 0) + ",\"eg\":" + String(live.eco_gear) +
        ",\"ov\":" + n(live.oil_v, 2) + ",\"obd\":" + String(live.obd_ok_ms && millis() - live.obd_ok_ms < 2000 ? 1 : 0);
    // Slow-changing status fields ride along only once a second (every 10th A frame): about 40% less to send.
    static uint8_t slow_n = 0;
    if (slow_n++ % 10 == 0) s = s +
        // oh: PCM readings per second, om: 0 polling / 1 streaming, qh: QuarterHorse 0 none / 1 connected / 2 logging, qn: samples in its log
        ",\"oh\":" + String(live.obd_hz) + ",\"om\":" + String(obd_mode()) + ",\"qh\":" + String(qh_logging() ? 2 : (live.qh_ms && millis() - live.qh_ms < 2000) ? 1 : 0) +
        ",\"qn\":" + String(live.qh_samples) + ",\"as\":" + String(live.afr_src) + ",\"ka\":" + String(live.knock_all) + ",\"kc\":" + String(live.knock_ctl) + ",\"od\":" + String(settings.oil_div, 1) + ",\"os\":" + String(settings.obd_safe ? 1 : 0) + ",\"of\":" + String(settings.obd_stream ? 1 : 0) + ",\"rr\":" + String((int)esp_reset_reason()) + ",\"up\":" + String(millis() / 1000);
    s += "}";
  } else {
    s = "{\"f\":\"B\",\"mpg\":" + n(live.mpg_inst, 1) + ",\"trip\":" + n(live.mpg_trip, 1) + ",\"mi\":" + n(live.trip_miles, 1) +
        ",\"gal\":" + n(live.fuel_gal, 1) + ",\"fv\":" + n(live.fuel_v, 2) + ",\"ff\":" + n(live.fuel_fast, 2) + ",\"vb\":" + n(live.vbat, 1) +
        ",\"sf\":" + String(live.shift_from) + ",\"st\":" + String(live.shift_to) + ",\"sr\":" + n(live.shift_rpm, 0) +
        ",\"sn\":" + String(live.shift_count) + ",\"park\":" + String(relays_park_on() ? 1 : 0) + ",\"wl\":" + String(relays_win_pct(0)) + ",\"wr\":" + String(relays_win_pct(1)) +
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

void ble_evt(const String& s) { if (cEvt) evt(s); }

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
  while (xQueueReceive(cmdq, &m, 0) == pdTRUE) handle(String(m.s));
  // The same commands typed over USB serial ("cmd <text>"), so every phone button can be tested from the laptop.
  static String sline;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { if (sline.startsWith("cmd ")) { Serial.println("CMD " + sline.substring(4)); handle(sline.substring(4)); } sline = ""; }
    else if (sline.length() < 80) sline += c;
  }
  // Count live links instead of trusting one flag: iOS can hold its own link (media remote) next to
  // Bluefy's, and either one closing would otherwise stop the data to the page.
  NimBLEServer* srv = NimBLEDevice::getServer();
  if (!srv || srv->getConnectedCount() == 0) return;
  if (media_release_at && (int32_t)(millis() - media_release_at) >= 0) {
    uint8_t zero = 0; cMedia->setValue(&zero, 1); cMedia->notify(); media_release_at = 0;
  }
  if (downloading) pump_download();
  // Every 50 ms: G (20/s, has RPM + MPH), and every other time also frame A (5/s) or one of B-F (each once a second).
  static uint8_t tick = 0; static int other = 1;
  // No page reading: one G + one A frame a second, so the link stays clear for the page's connect steps.
  bool page_on = page_seen_ms && (int32_t)(millis() - page_seen_ms) < 6000;
  if (!page_on) {
    if (millis() - last_live >= 1000) { last_live = millis(); send_g(); send_frame(0); }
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
