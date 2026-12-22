// Every phone button and every typed command (firmware v2). Moved here from v1's ble_link.cpp unchanged, apart from:
//  - the body relay commands are gone (no relay board),
//  - "obd stream" / "obd fast" just explain that streaming was removed,
//  - new: "test bench|board|car", "obd log|raw|off|on|status", "usb", "help" (v2_commands below).
// Replies go to the phone's EVT characteristic and to the USB serial log ("EVT ...").
#include "box.h"

bool ble_media(const String& what);
void ble_download_start();

namespace {
void evt(const String& s) { ble_evt(s); }
String n(float v, int d) { return isnan(v) ? String("null") : String(v, d); }
void run_test(const String& which, bool from_phone);
// Multi-line text to the phone: one EVT per line.
void evt_lines(const String& prefix, const String& text) {
  int a = 0;
  while (a < (int)text.length()) { int b = text.indexOf('\n', a); if (b < 0) b = text.length(); evt(prefix + text.substring(a, b)); a = b + 1; }
}

bool v2_commands(const String& cmd, bool from_phone) {
  if (cmd == "test bench" || cmd == "test board" || cmd == "test car") { run_test(cmd.substring(5), from_phone); return true; }
  if (cmd == "obd status") { evt("msg:OBD " + obd_status()); return true; }
  if (cmd == "obd off") { obd_pause(true); evt("msg:OBD polling off (obd on to resume)"); return true; }
  if (cmd == "obd on") { obd_pause(false); evt("msg:OBD polling on"); return true; }
  if (cmd == "obd log" || cmd.startsWith("obd log ")) { int k = cmd.length() > 8 ? cmd.substring(8).toInt() : 40; obd_dump(k > 0 ? k : 40); if (from_phone) evt("msg:OBD log printed on the USB serial port"); return true; }
  if (cmd.startsWith("obd raw ")) { evt("msg:OBD " + cmd.substring(8) + " -> " + obd_raw(cmd.substring(8))); return true; }
  if (cmd == "usb") { String r = usb_report(); Serial.println(r); if (from_phone) evt_lines("obd:", r); return true; }
  if (cmd == "usb regs") { String r = usb_regs(); Serial.println(r); if (from_phone) evt_lines("obd:", r); return true; }
  if (cmd == "usb opt") { evt("msg:USB test options " + String((unsigned)usb_diag_opt()) + " (0 = normal)"); return true; }
  if (cmd.startsWith("usb opt ")) {
    long v = cmd.substring(8).toInt();
    if (v < 0 || v > 63) { evt("msg:usb opt takes 0-63"); return true; }
    usb_diag_set((uint32_t)v); evt("msg:USB test options " + String(v) + " saved, restarting the box");
    Serial.flush(); delay(300); ESP.restart(); return true;
  }
  if (cmd == "help") {
    Serial.println(
      "Commands (type them here, or \"cmd <text>\" like v1):\n"
      "  status            one-line health check\n"
      "  test bench        self-test on the bench: I2C, ADCs, G sensor, SD card, USB jack, Bluetooth, OBD adapter\n"
      "  test board        OBD board test: OBD cable OUT of the car, box powered from the car (expect NO DATA)\n"
      "  test car          OBD car test: cable IN the car, key on / engine running (expect 41 00, 41 0C ...)\n"
      "  obd status        adapter, PCM answers, errors in the last 10 s\n"
      "  obd log [n]       last n OBD exchanges: command, reply text + hex, result, ms\n"
      "  obd raw <cmd>     send one adapter command or PCM read (read-only filter), show the raw answer\n"
      "  obd off | obd on  stop / restart OBD polling   obd scan: find the adapter again\n"
      "  usb               every USB device seen since power-up, QuarterHorse state\n"
      "  usb regs          the ESP32's USB pin / PHY / host-port registers\n"
      "  usb opt [N]       USB jack test options, saved, box restarts (1 host before BLE, 4 tx edge,\n"
      "                    8 swap D+/D-, 16 clear RTC pad overrides, 32 serial/JTAG pad off; add up; 0 = normal)\n"
      "  qh start|stop|status, dtc, mark, list, fills, g zero, run arm, log start|stop ... (same as the phone)");
    return true;
  }
  return false;
}
}  // namespace

void cmd_handle(String cmd, bool from_phone) {
  cmd.trim();
  if (!cmd.length()) return;
  if (v2_commands(cmd, from_phone)) return;
  if (cmd == "list") { evt("list:" + log_list()); return; }
  if (cmd.startsWith("get ")) {
    if (log_open_read(cmd.substring(4))) { ble_download_start(); evt("ok:" + cmd); }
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
  // "wb tap on|off": wideband output wired to the box itself, for cars whose PCM can't read it
  if (cmd == "wb tap on" || cmd == "wb tap off") {
    settings.wb_tap = cmd == "wb tap on"; settings_save(); evt(settings.wb_tap ? "msg:Wideband: using the wire into the box" : "msg:Wideband: from the PCM only"); return;
  }
  // Boost sensor on the fuel pressure input (rev A plug pin 11): "boost on|off", "boost zero" (engine off), "boost max <psi>" (0 = none)
  if (cmd == "boost on" || cmd == "boost off") {
    settings.boost = cmd == "boost on"; live.map_psia = live.boost_psi = live.fuel_psi = NAN; settings_save();
    evt(settings.boost ? "msg:Boost sensor on (the fuel pressure input now reads boost)" : "msg:Boost sensor off (the input reads fuel pressure)"); return;
  }
  if (cmd == "boost zero") { evt("msg:" + boost_zero()); return; }
  if (cmd.startsWith("boost max ")) {
    float p = cmd.substring(10).toFloat();
    if (p < 0 || p > 35) { evt("msg:Boost limit must be 0 (none) to 35 psi"); return; }
    settings.boost_max = p; settings_save(); evt(p > 0 ? "msg:Boost warning above " + String(p, 0) + " psi" : String("msg:Boost warning off")); return;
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
  if (cmd.startsWith("media ")) { evt((ble_media(cmd.substring(6)) ? "ok:" : "err:") + cmd); return; }
  if (cmd == "status") { evt("msg:" + status_line()); return; }
  if (cmd.startsWith("time ")) {   // "time <unix> <minutes east of UTC>" from the page on connect (names the QH logs)
    String r = cmd.substring(5); int sp = r.indexOf(' ');
    clock_set((uint32_t)strtoul(r.c_str(), nullptr, 10), sp > 0 ? r.substring(sp + 1).toInt() : 0);
    return;   // quiet
  }
  if (cmd == "dtc") { evt(obd_dtc(false)); return; }
  if (cmd == "dtc clear") { evt(obd_dtc(true)); return; }
  if (cmd == "mark") { evt("mark:" + qh_mark()); return; }
  if (cmd == "obd scan") { obd_rescan(); evt("msg:Looking for the OBD adapter again"); return; }
  // v1's experimental streaming switch: the PCM never sent packets, so v2 always polls. Kept so the page's button answers.
  if (cmd == "obd stream" || cmd.startsWith("obd fast ")) {
    if (settings.obd_stream) { settings.obd_stream = false; settings_save(); }
    evt("msg:Streaming was removed in firmware v2 (the PCM ignored it). The box always uses normal polling.");
    return;
  }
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
  evt("err:" + cmd);   // unknown (v1's relay board commands are gone in v2)
}


namespace {
void run_test(const String& which, bool from_phone) {
  test_to_phone(from_phone);
  bool ok = which == "bench" ? test_bench() : obd_test(which);
  test_to_phone(false);
  evt(String("msg:Self-test ") + which + (ok ? ": all passed" : ": something failed (see the list)"));
}
}  // namespace
