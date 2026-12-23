// PCM link, firmware v2 (Dec 19 2026), written from scratch.
//
// Two ways to the PCM, same commands on both (SAE J1850 PWM, ATSP1):
//  - USB: an OBD adapter on the box's USB-A jack (the OBDLink EX, STN2232, FTDI FT-X; usbhost.cpp is the cable).
//    Used whenever one is plugged in. Added Dec 19 after Tests 1 and 2 showed the SparkFun board's bus side is dead
//    while the OBDLink EX read the PCM perfectly.
//  - UART: the SparkFun OBD-II UART board (STN1110, says "ELM327 v1.4b") on Serial1.
// READ-ONLY: the box only ever sends mode 01 (live data), 03 (read codes), 04 (clear codes: phone, 2 taps,
// engine off) and 23 (read PCM RAM). Nothing that writes to the PCM exists in this file.
//
// What is new compared with v1:
//  - Every exchange (command, raw reply bytes, how long it took, what kind of answer it was) goes in a ring of
//    the last 160. "obd log" on the laptop prints them, so we can see exactly what was sent and what came back.
//  - Every answer is sorted: OK (the reading we asked for), NO DATA (nothing answered on the bus: key off or
//    cable out), BUS ERROR / FB ERROR / DATA ERROR (the adapter's own report of an electrical fault on the bus
//    wires), BUS BUSY, ? (adapter didn't understand), TIMEOUT (no '>' prompt from the adapter at all) and
//    ADAPTER RESTARTED (its power-up banner or "LV RESET" showed up in a reply).
//  - No reset loops. While the PCM doesn't answer, the box slows down (1 request a second) and checks the
//    adapter itself with ATI every 10 s. Only an adapter that stops answering gets set up again.
//  - A timed-out request is cancelled (CR, wait for '>') before the next one, so a late reply can never be
//    taken as the answer to the next request.
//  - Built-in self-tests ("test board", "test car") and "obd raw <cmd>" for one-off reads (read-only filter).
//  - Rapid-packet streaming is gone: the PCM (CDAN4) accepted the packet setup but never sent a packet.
#include "box.h"
#include <esp_task_wdt.h>
#include <esp_heap_caps.h>

void ble_pump();   // ble.cpp: frames + downloads only (no commands), for use inside blocking waits

namespace {
HardwareSerial& U = Serial1;

// ---------------------------------------------------------------- link to the adapter (USB jack or Serial1)
bool on_usb = false;                 // talking to the USB adapter right now (else the OBD board on Serial1)
uint8_t ub[256]; int ub_n = 0, ub_i = 0;   // bytes already taken from the USB link
int t_avail() {
  if (!on_usb) return U.available();
  if (ub_i >= ub_n) { ub_n = usb_obd_read(ub, sizeof ub); ub_i = 0; }
  return ub_n - ub_i;
}
int t_read() {
  if (!on_usb) return U.read();
  if (ub_i >= ub_n && t_avail() <= 0) return -1;
  return ub[ub_i++];
}
void t_write(const uint8_t* b, int n) {
  if (!on_usb) { U.write(b, n); return; }
  int k = 0; uint32_t t = millis();
  while (k < n && millis() - t < 200) { int w = usb_obd_write(b + k, n - k); k += w; if (!w && !usb_obd_ready()) break; }
}
void t_print(const char* s) { t_write((const uint8_t*)s, strlen(s)); }
void t_print(char c) { t_write((const uint8_t*)&c, 1); }
void t_flush() {
  if (!on_usb) { U.flush(); return; }
  uint32_t t = millis();
  while (!usb_obd_tx_idle() && millis() - t < 200) delay(1);
}
void t_baud(uint32_t r) {
  if (!on_usb) { U.updateBaudRate(r); return; }
  usb_obd_baud(r);
  ub_n = ub_i = 0;
}
const char* link_name() { return on_usb ? "USB adapter" : "OBD board"; }

// ---------------------------------------------------------------- answers
enum Res : uint8_t { RS_OK, RS_NODATA, RS_BUSERR, RS_FBERR, RS_DATAERR, RS_BUSY, RS_UNABLE, RS_QMARK, RS_RESTART, RS_STOPPED,
                     RS_TIMEOUT, RS_OTHER, RS_N };
const char* const RES_NAME[RS_N] = {"OK", "NO DATA", "BUS ERROR", "FB ERROR", "DATA ERROR", "BUS BUSY",
                                   "UNABLE TO CONNECT", "?", "ADAPTER RESTARTED", "STOPPED", "TIMEOUT", "OTHER"};
bool is_bus_fault(Res r) { return r == RS_BUSERR || r == RS_FBERR || r == RS_DATAERR; }

// One exchange in the ring. rep keeps the raw reply bytes (CRs included) for the hex dump.
struct Ex { uint32_t at; uint16_t ms; uint8_t res; uint8_t n; char cmd[20]; char rep[76]; };
constexpr int RING = 160;
Ex* ring = nullptr; int ring_head = 0, ring_count = 0;
uint32_t res_total[RS_N] = {0}, res_win[RS_N] = {0}, res_last[RS_N] = {0};   // since boot, this 10 s window, last window
uint32_t win_ms = 0;
uint32_t stray_bytes = 0;            // bytes that arrived when nothing was asked (late replies)

// ---------------------------------------------------------------- link state
enum Phase { PH_FIND, PH_RUN, PH_OFF };
Phase ph = PH_FIND;
uint32_t baud = 9600;                // rate the box talks to the adapter at right now
bool found = false;                  // adapter answered ATI since the last find
String adapter_id, stn_id;           // ATI / STI answers
uint32_t next_find_ms = 0, find_gap = 2000; int find_fails = 0;
bool blocking = false;               // a blocking exchange (find, test, raw) is running
bool need_resync = false;            // settings may have been changed by a raw command: send the setup list again

// Current exchange
char cur[24]; char want[8]; uint32_t t_sent = 0; uint16_t t_out = 0; bool busy = false;
char rx[192]; int rx_n = 0;
bool draining = false; uint32_t drain_until = 0; bool drain_cr = false;   // after a timeout: swallow bytes until '>'
bool finding = false;                // probing baud rates: a timeout just means wrong rate, no draining

// ---------------------------------------------------------------- live readings
uint32_t good_count = 0, count_ms = 0;
uint32_t last_good_ms = 0, last_bad_ms = 0; Res last_bad = RS_OK; char last_bad_cmd[20] = "";
int bus_fault_run = 0;               // bus faults in a row
int timeout_run = 0;                 // adapter silences in a row (no '>' at all)
uint32_t last_evt_ms = 0;            // rate limit for "obd:" lines to the phone
bool pcm_talking_said = false, pcm_silent_said = false;

// Polling plan. R = RPM, M = speed, L = wideband (PCM RAM 0x01A4), O = the next of the others.
const char SLOTS[] = "RMLRMLRMO";
const uint8_t OTHERS[] = {0x11, 0x10, 0x11, 0x04, 0x11, 0x0E, 0x11, 0x05, 0x0F, 0x03, 0x06, 0x07, 0x08, 0x09, 0x14, 0x18};
const uint8_t WOT_OTHERS[] = {0x11, 0x10, 0x0E};
int slot_i = 0, other_i = 0;
uint32_t last_mis_ms = 0;
uint32_t last_dmr_ms = 0; int dmr_fail = 0; bool dmr_got = false;
uint32_t last_probe_ms = 0; int probe_fails = 0;
int dtc_req = 0;                     // 1 read, 2 clear

// Job queue: what to send next. kind tells the reply handler what to do with the answer.
enum Kind : uint8_t { K_PID, K_DMR, K_HDR, K_SETUP, K_DTC, K_PROBE, K_BATCH_END };
struct Job { char cmd[20]; char want[8]; uint16_t timeout; Kind kind; uint16_t arg; };
Job jobs[16]; int jq_n = 0, jq_i = 0;
Job running;

void olog(const String& s) { Serial.println(s); ble_evt("obd:" + s); }
void olog_rl(const String& s, uint32_t gap = 10000) {   // rate-limited phone line (always on serial)
  uint32_t now = millis();
  if (!last_evt_ms || now - last_evt_ms >= gap) { last_evt_ms = now; olog(s); } else Serial.println(s);
}

// Waits inside blocking steps keep the watchdog, the phone frames and downloads going.
void obd_wait(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) { esp_task_wdt_reset(); ble_pump(); delay(2); }
}

int hexb(const char* s) { char b[3] = {s[0], s[1], 0}; return (int)strtol(b, nullptr, 16); }

// ---------------------------------------------------------------- one exchange
Res classify(const char* reply, const char* wanted, const char* cmd) {
  // Compare without spaces, upper case.
  char u[192]; int k = 0;
  for (int i = 0; reply[i] && k < (int)sizeof(u) - 1; i++) { char c = reply[i]; if (c == ' ') continue; u[k++] = toupper((unsigned char)c); }
  u[k] = 0;
  bool asked_id = !strncmp(cmd, "ATZ", 3) || !strncmp(cmd, "ATI", 3) || !strncmp(cmd, "ATWS", 4);
  if (wanted[0] && strstr(u, wanted)) return RS_OK;
  if (strstr(u, "LVRESET") || (!asked_id && strstr(u, "ELM327V"))) return RS_RESTART;
  if (strstr(u, "BUSERROR")) return RS_BUSERR;
  if (strstr(u, "FBERROR")) return RS_FBERR;
  if (strstr(u, "DATAERROR")) return RS_DATAERR;
  if (strstr(u, "BUSBUSY")) return RS_BUSY;
  if (strstr(u, "UNABLETOCONNECT")) return RS_UNABLE;
  if (strstr(u, "NODATA")) return RS_NODATA;
  if (strstr(u, "STOPPED")) return RS_STOPPED;
  if (strchr(u, '?')) return RS_QMARK;
  if (!wanted[0]) return RS_OK;   // no particular answer expected
  return RS_OTHER;
}

void ring_add(const char* cmd, const char* rep, int n, Res r, uint32_t ms) {
  res_total[r]++; res_win[r]++;
  if (!ring) return;
  Ex& e = ring[ring_head];
  e.at = millis(); e.ms = (uint16_t)min<uint32_t>(ms, 65535); e.res = r;
  strncpy(e.cmd, cmd, sizeof(e.cmd) - 1); e.cmd[sizeof(e.cmd) - 1] = 0;
  e.n = (uint8_t)min(n, (int)sizeof(e.rep));
  memcpy(e.rep, rep, e.n);
  ring_head = (ring_head + 1) % RING; if (ring_count < RING) ring_count++;
}

String printable(const char* b, int n) {
  String s;
  for (int i = 0; i < n; i++) {
    char c = b[i];
    if (c == '\r') s += '|'; else if (c == '\n') continue; else if (c >= 32 && c < 127) s += c; else s += '.';
  }
  return s;
}
String hexdump(const char* b, int n, int max_n = 40) {
  String s; char h[4];
  for (int i = 0; i < n && i < max_n; i++) { snprintf(h, sizeof h, "%02X ", (uint8_t)b[i]); s += h; }
  if (n > max_n) s += "...";
  s.trim(); return s;
}

void tx(const char* cmd, const char* wanted, uint16_t timeout) {
  int stray = 0;
  while (t_avail()) { t_read(); stray++; }
  if (stray && !draining) stray_bytes += stray;
  strncpy(cur, cmd, sizeof(cur) - 1); cur[sizeof(cur) - 1] = 0;
  strncpy(want, wanted, sizeof(want) - 1); want[sizeof(want) - 1] = 0;
  rx_n = 0; rx[0] = 0;
  t_print(cmd); t_print('\r');
  t_sent = millis(); t_out = timeout; busy = true; draining = false;
}

// Collect bytes. Returns true when the exchange is over: '>' seen (result classified) or timed out.
bool rx_poll(Res& res) {
  while (t_avail()) {
    char c = (char)t_read();
    if (draining) { if (c == '>') draining = false; continue; }
    if (!busy) { stray_bytes++; continue; }
    if (c == '>') {
      rx[rx_n] = 0; busy = false;
      // Trim leading/trailing CR for the reply text.
      res = classify(rx, want, cur);
      ring_add(cur, rx, rx_n, res, millis() - t_sent);
      return true;
    }
    if (c == '\n' || c == 0) continue;
    if (rx_n < (int)sizeof(rx) - 1) rx[rx_n++] = c;
  }
  if (draining && (int32_t)(millis() - drain_until) > 0) {
    // Still no '>': interrupt it with a CR (only now: a CR to an idle adapter REPEATS the last command).
    if (!drain_cr) { t_print('\r'); drain_cr = true; drain_until = millis() + 300; }
    else draining = false;
  }
  if (busy && millis() - t_sent > t_out) {
    rx[rx_n] = 0; busy = false;
    res = RS_TIMEOUT;
    ring_add(cur, rx, rx_n, res, millis() - t_sent);
    // Let the adapter finish (its own bus timeout always ends with '>') and throw that late answer away, so it
    // can never be read as the answer to the next request.
    draining = !finding; drain_cr = false; drain_until = millis() + 1500;
    return true;
  }
  return false;
}

// Blocking exchange (find, setup, tests, raw). Out gets the reply text ('|' for CR).
Res xfer(const char* cmd, const char* wanted, uint16_t timeout, String* out = nullptr) {
  // Let a running polling exchange finish (or time out) first.
  Res r;
  while (busy || draining) { if (rx_poll(r)) {} esp_task_wdt_reset(); delay(1); }
  tx(cmd, wanted, timeout);
  while (!rx_poll(r)) { esp_task_wdt_reset(); ble_pump(); delay(1); }
  // After a timeout, give the cancel a moment so the next command starts clean.
  if (r == RS_TIMEOUT) { while (draining) { Res d; rx_poll(d); esp_task_wdt_reset(); delay(2); } }
  if (out) *out = printable(rx, rx_n);
  return r;
}

// ---------------------------------------------------------------- decoding (same formulas as v1, checked)
void got_reading() { live.obd_ok_ms = millis(); last_good_ms = live.obd_ok_ms; good_count++; bus_fault_run = 0; }

void flags_1016(uint8_t f16, uint8_t f17) {
  live.imrc_cmd = (f16 >> 4) & 1;                       // 0x1016 bit 4: PCM commands the IMRC plates open
  live.fan_lo = (f16 >> 2) & 1; live.fan_hi = (f16 >> 3) & 1;   // bits 2/3: fan relays
  live.ac = f17 & 1;                                    // 0x1017 bit 0: A/C clutch
  live.pcm_flags_ms = millis();
}

void iegr_raw(uint16_t raw) {   // PCM register 0x01A4 = IEGR input, where the AEM wideband is wired (pin 65)
  float v = raw / 12800.0f;
  live.wb_pcm_v = v;
  wb_from_pcm(v, 1);
}

void imrc_word(uint16_t raw) {
  live.imrc_v = raw * 5.0f / 65536.0f;
  live.imrc_pos = (raw >= 0x3200) ? 0 : (raw >= 0x1900 && raw <= 0x2D00) ? 1 : 2;
  live.imrc_ok_ms = millis();
}

// Mode 01 answer, headers off: "41" <pid> <A> [<B>].
bool decode_pid(uint8_t pid, const char* r) {
  char key[5]; snprintf(key, sizeof key, "41%02X", pid);
  char u[192]; int k = 0;
  for (int i = 0; r[i] && k < (int)sizeof(u) - 1; i++) if (r[i] != ' ') u[k++] = toupper((unsigned char)r[i]);
  u[k] = 0;
  const char* p = strstr(u, key);
  if (!p) return false;
  p += 4;
  if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1])) return false;
  int A = hexb(p), B = (isxdigit((unsigned char)p[2]) && isxdigit((unsigned char)p[3])) ? hexb(p + 2) : 0;
  got_reading();
  switch (pid) {
    case 0x0C: if (!qh_fresh()) { live.rpm = (A * 256 + B) / 4.0f; live.rpm_ms = millis(); } break;
    case 0x0D: if (!qh_fresh()) { live.mph = A * 0.621371f; live.mph_ms = millis(); } break;   // km/h -> mph
    case 0x10: live.maf_gs = (A * 256 + B) / 100.0f; break;
    case 0x11: live.tp_pct = A * 100.0f / 255.0f; break;
    case 0x04: live.load_pct = A * 100.0f / 255.0f; break;
    case 0x0E: live.spark_deg = A / 2.0f - 64.0f; break;
    case 0x05: live.ect_f = (A - 40) * 1.8f + 32; break;
    case 0x0F: live.iat_f = (A - 40) * 1.8f + 32; break;
    case 0x03: live.fuel_loop = (A == 2 || A == 16) ? 1 : 0; break;   // 2 / 16 = closed loop, 1 / 4 / 8 = open loop
    case 0x06: live.stft1 = (A - 128) * 100.0f / 128.0f; break;
    case 0x07: live.ltft1 = (A - 128) * 100.0f / 128.0f; break;
    case 0x08: live.stft2 = (A - 128) * 100.0f / 128.0f; break;
    case 0x09: live.ltft2 = (A - 128) * 100.0f / 128.0f; break;
    case 0x14: live.o2b1 = A / 200.0f; break;
    case 0x18: live.o2b2 = A / 200.0f; break;
  }
  return true;
}

// Mode 23 answer (CRAI8 Report_dmr_data): "63" <addr hi> <addr lo> <4 bytes starting at that address>.
bool decode_dmr(const char* r, uint16_t addr, uint8_t* out) {
  char key[7]; snprintf(key, sizeof key, "63%04X", addr);
  char u[192]; int k = 0;
  for (int i = 0; r[i] && k < (int)sizeof(u) - 1; i++) if (r[i] != ' ') u[k++] = toupper((unsigned char)r[i]);
  u[k] = 0;
  const char* p = strstr(u, key);
  if (!p || (int)strlen(p) < 6 + 8) return false;
  for (int i = 0; i < 4; i++) out[i] = hexb(p + 6 + 2 * i);
  return true;
}

// Misfire counters. The PCM adds them up over a block of about 1,000 engine turns, then starts again from zero, so a
// count that went up adds the difference and a count that went down adds what the new block has so far. The first look
// only sets the starting point: right after a start the PCM can still show the last drive's numbers.
constexpr uint16_t MIS_RAM = 0x1508, MIS_CHECKED_RAM = 0x1500;
constexpr int MIS_ALERT = 10;                  // on one cylinder within the current and the previous minute
int mis_last[8] = {-1, -1, -1, -1, -1, -1, -1, -1}, mis_checked_last = -1;
int mis_cur[8] = {0}, mis_prev[8] = {0}; uint32_t mis_min_ms = 0;
int counted_since(int& last, int v) { int add = last < 0 ? 0 : v >= last ? v - last : v; last = v; return add; }
void mis_word(int cyl, uint16_t v) {           // cyl 0-7
  if (v > 2000) return;                        // more than a block holds: not a counter in this PCM's program
  int add = counted_since(mis_last[cyl], v);
  live.mis_total[cyl] += add; mis_cur[cyl] += add;
}
void mis_update(uint32_t now) {
  if (now - mis_min_ms > 60000) { mis_min_ms = now; for (int i = 0; i < 8; i++) { mis_prev[i] = mis_cur[i]; mis_cur[i] = 0; } }
  int worst = 0;
  for (int i = 1; i < 8; i++) if (mis_cur[i] + mis_prev[i] > mis_cur[worst] + mis_prev[worst]) worst = i;
  live.mis_cyl = mis_cur[worst] + mis_prev[worst] >= MIS_ALERT ? worst + 1 : 0;
}

bool dmr_apply(uint16_t addr, const char* r) {
  uint8_t b[4];
  if (!decode_dmr(r, addr, b)) return false;
  switch (addr) {
    case 0x1014: flags_1016(b[2], b[3]); break;                                   // 0x1016, 0x1017
    case 0x0482: imrc_word(b[0] | (b[1] << 8)); break;                            // IMRC position A/D
    case 0x0952: live.imrc_fault = ((b[0] >> 7) & 1) | (((b[2] >> 7) & 1) << 1); break;   // 0x0952 / 0x0954 bit 7
    case 0x1684: live.imrc_timer_s = b[0] / 8.0f; break;                          // IMRC fault timer
    case MIS_CHECKED_RAM: live.mis_checked += counted_since(mis_checked_last, b[0] | (b[1] << 8)); break;
    case MIS_RAM: case MIS_RAM + 4: case MIS_RAM + 8: case MIS_RAM + 12: {        // two cylinders per read
      int c = (addr - MIS_RAM) / 2;
      mis_word(c, b[0] | (b[1] << 8)); mis_word(c + 1, b[2] | (b[3] << 8));
      break;
    }
    case 0x13FC: live.knock_all = b[0]; live.knock_ctl = b[1]; break;             // knock counters (bin 1f+)
    case 0x01A4: iegr_raw(b[0] | (b[1] << 8)); break;                             // wideband volts x12800
    case 0x1088:                                                                  // battery volts x16
      live.pcm_vbat = b[0] / 16.0f; live.pcm_vbat_ms = millis();
      if (live.pcm_vbat > 5.0f && live.pcm_vbat < 17.0f) live.vbat = live.pcm_vbat;
      break;
  }
  got_reading();
  return true;
}

// "43" lines carry 3 codes each (2 bytes per code, 0000 = empty).
String parse_dtcs(const char* r) {
  String out, all(r);
  all.replace(" ", ""); all.toUpperCase();
  int a = 0;
  while (a < (int)all.length()) {
    int b = all.indexOf('\r', a); if (b < 0) b = all.length();
    String ln = all.substring(a, b); a = b + 1;
    if (!ln.startsWith("43") || ln.length() < 6) continue;
    for (int i = 2; i + 4 <= (int)ln.length(); i += 4) {
      int hi = hexb(ln.c_str() + i), lo = hexb(ln.c_str() + i + 2); if (!hi && !lo) continue;
      char c[7]; snprintf(c, sizeof c, "%c%d%X%02X", "PCBU"[hi >> 6], (hi >> 4) & 3, hi & 0xF, lo);
      if (out.indexOf(c) < 0) { if (out.length()) out += ','; out += c; }
    }
  }
  return out;
}

// ---------------------------------------------------------------- find + setup (blocking, a few seconds at most)
const char* const SETUP_CMDS[] = {"ATE0", "ATL0", "ATS0", "ATH0", "ATAT2", "ATSP1", "ATSH616AF1"};
constexpr int N_SETUP = sizeof(SETUP_CMDS) / sizeof(SETUP_CMDS[0]);

// Does the adapter answer ATI at this rate? A bare CR first stops anything it is still doing (monitoring).
bool try_rate(uint32_t r, String* id) {
  t_baud(r); obd_wait(20);
  // A bare CR stops a monitor (ATMA) left running; an idle adapter answers it by repeating its last command,
  // so wait until the line has been quiet for 120 ms (at most ~1.2 s) before asking.
  t_print('\r'); t_flush();
  uint32_t t0 = millis(), quiet = millis();
  while (millis() - t0 < 1200 && millis() - quiet < 120) { if (t_avail()) { t_read(); quiet = millis(); } else obd_wait(2); }
  while (t_avail()) t_read();
  for (int attempt = 0; attempt < 2; attempt++) {
    finding = true;
    String t; Res res = xfer("ATI", "ELM", 350, &t);
    finding = false;
    if (res == RS_OK || t.indexOf("STN") >= 0 || t.indexOf("ELM") >= 0) { if (id) *id = t; return true; }
    Serial.printf("OBD find: %u baud -> %s \"%s\"\n", (unsigned)r, RES_NAME[res], t.c_str());
    // A clean prompt means this IS the right rate (the answer was something left over): ask once more.
    if (res == RS_TIMEOUT || rx_n == 0) return false;
  }
  return false;
}

// STBR: adapter says OK at the old rate, switches, sends its ID at the new rate and waits ~75 ms for a CR.
// Without the CR it goes back to the old rate by itself, so a failed switch never strands it.
bool switch_115200() {
  while (t_avail()) t_read();
  t_print("STBR 115200\r");
  String r; uint32_t t = millis();
  while (millis() - t < 300 && r.indexOf("OK") < 0 && r.indexOf('?') < 0) { if (t_avail()) r += (char)t_read(); }
  if (r.indexOf("OK") < 0) { Serial.println("OBD: adapter refused STBR 115200, staying at " + String(baud)); return false; }
  t_flush(); t_baud(115200);
  r = ""; t = millis();
  if (on_usb) { obd_wait(15); while (t_avail()) t_read(); }   // the ID can arrive before the USB chip has switched: don't wait for it
  else while (millis() - t < 200) { if (t_avail()) { char c = t_read(); r += c; if (c == '\r' && r.length() > 3) break; } }
  t_print('\r');
  String r2; t = millis();
  while (millis() - t < 300 && r2.indexOf('>') < 0) { if (t_avail()) r2 += (char)t_read(); }
  if (r2.indexOf('>') >= 0) { baud = 115200; return true; }
  t_baud(baud); obd_wait(150); t_print('\r'); obd_wait(50); while (t_avail()) t_read();
  Serial.println("OBD: 115200 handshake failed, staying at " + String(baud));
  return false;
}

// Setup list on an adapter that is already answering. Returns how many commands failed.
int send_setup(String* report) {
  int bad = 0;
  for (int i = 0; i < N_SETUP; i++) {
    String t; Res r = xfer(SETUP_CMDS[i], "OK", 1000, &t);
    if (r != RS_OK) { bad++; if (report) *report += String(" ") + SETUP_CMDS[i] + "=" + RES_NAME[r]; }
  }
  return bad;
}

bool find_and_setup() {
  blocking = true;
  String id;
  bool ok = false;
  // Rate order: the one in use, then the adapter's usual default, then the rest. The OBD board starts at 9600; the
  // OBDLink EX (STN2232 behind an FTDI chip) is set at the factory, most likely 115200.
  const uint32_t RATES_UART[] = {baud, 9600, 115200, 38400, 57600, 19200, 230400};
  const uint32_t RATES_USB[] = {baud, 115200, 38400, 9600, 57600, 230400, 500000, 19200};
  const uint32_t* RATES = on_usb ? RATES_USB : RATES_UART;
  int NR = on_usb ? (int)(sizeof(RATES_USB) / sizeof(RATES_USB[0])) : (int)(sizeof(RATES_UART) / sizeof(RATES_UART[0]));
  uint32_t at = 0;
  for (int i = 0; i < NR && !ok; i++) {
    bool dup = false; for (int k = 0; k < i; k++) if (RATES[k] == RATES[i]) dup = true;
    if (dup) continue;
    if (on_usb != usb_obd_ready()) break;   // the USB adapter was plugged in or out: start over
    if (try_rate(RATES[i], &id)) { at = RATES[i]; ok = true; }
  }
  if (!ok) {
    found = false; blocking = false;
    if (!on_usb) { t_baud(9600); baud = 9600; } else baud = 115200;
    return false;
  }
  baud = at;
  if (on_usb) {
    // Reset to defaults. ATZ may put the STN back to its saved rate, so look for it again, the found rate first.
    t_print("ATZ\r"); t_flush(); obd_wait(1300);
    while (t_avail()) t_read();
    bool back = false;
    for (int i = -1; i < NR && !back; i++) {
      uint32_t r = i < 0 ? at : RATES[i];
      if (i >= 0 && r == at) continue;
      if (i < 0) {   // still at the same rate: the adapter is fresh and idle, ask ATI straight away
        finding = true; String t; Res res = xfer("ATI", "ELM", 600, &t); finding = false;
        if (res == RS_OK || t.indexOf("ELM") >= 0 || t.indexOf("STN") >= 0) { id = t; back = true; }
      } else if (try_rate(r, &id)) { baud = r; back = true; }
    }
    if (!back) { found = false; blocking = false; baud = 115200; return false; }
  } else if (baud != 9600) {
    // Reset to defaults. ATZ puts the STN back to its saved rate (9600 on this board).
    t_print("ATZ\r"); t_flush(); obd_wait(1300);
    t_baud(9600); baud = 9600; obd_wait(20);
    if (!try_rate(9600, &id)) { found = false; blocking = false; return false; }
  } else {
    String t; xfer("ATZ", "ELM", 2500, &t);
    obd_wait(100);
    xfer("ATI", "ELM", 1000, &id);
  }
  // Keep just the ID ("ELM327 v1.4b"), not the echoed "ATI" in front of it.
  int e = id.indexOf("ELM"); if (e < 0) e = id.indexOf("STN");
  if (e > 0) id = id.substring(e);
  id.replace("|", " "); id.trim();
  adapter_id = id;
  String fails;
  int bad = send_setup(&fails);
  String sti; Res rs = xfer("STI", "STN", 600, &sti);
  stn_id = (rs == RS_OK) ? sti : String("");
  { int k = stn_id.indexOf("STN"); if (k > 0) stn_id = stn_id.substring(k); }
  stn_id.replace("|", " "); stn_id.trim();
  if (!settings.obd_safe && baud < 115200) switch_115200();
  found = true; blocking = false;
  need_resync = false;
  olog("OBD: adapter found on the " + String(link_name()) + (on_usb ? " (" + usb_obd_name() + ")" : String("")) + ": " + adapter_id +
       (stn_id.length() ? " / " + stn_id : String("")) + ", " + String(baud) + " baud" + (bad ? ", setup refused:" + fails : String(", setup OK")));
  return true;
}

// ---------------------------------------------------------------- scheduler
void push(const char* cmd, const char* wanted, uint16_t timeout, Kind kind, uint16_t arg = 0) {
  if (jq_n >= (int)(sizeof(jobs) / sizeof(jobs[0]))) return;
  Job& j = jobs[jq_n++];
  strncpy(j.cmd, cmd, sizeof(j.cmd) - 1); j.cmd[sizeof(j.cmd) - 1] = 0;
  strncpy(j.want, wanted, sizeof(j.want) - 1); j.want[sizeof(j.want) - 1] = 0;
  j.timeout = timeout; j.kind = kind; j.arg = arg;
}
void push_pid(uint8_t pid) { char c[8], w[6]; snprintf(c, sizeof c, "01%02X1", pid); snprintf(w, sizeof w, "41%02X", pid); push(c, w, 1000, K_PID, pid); }
void push_dmr(uint16_t addr) { char c[12], w[8]; snprintf(c, sizeof c, "2300%04X1", addr); snprintf(w, sizeof w, "63%04X", addr); push(c, w, 1000, K_DMR, addr); }

bool hdr_lost = false;   // putting the normal header back failed 3 times
bool pcm_talking() { return last_good_ms && millis() - last_good_ms < 2000; }

void plan() {
  jq_n = jq_i = 0;
  uint32_t now = millis();
  if (need_resync) { for (int i = 0; i < N_SETUP; i++) push(SETUP_CMDS[i], "OK", 1000, K_SETUP); need_resync = false; return; }
  // Adapter health check: ATI every 10 s while the PCM is silent, and right away after 3 silences in a row
  // (an adapter that restarted on its own is back at 9600 and can't understand the box at 115200).
  if ((!pcm_talking() && now - last_probe_ms > 10000) || timeout_run >= 3) { last_probe_ms = now; timeout_run = 0; push("ATI", "ELM", 600, K_PROBE); return; }
  if (dtc_req) { push(dtc_req == 2 ? "04" : "03", dtc_req == 2 ? "44" : "", 4000, K_DTC, dtc_req); return; }
  if (!pcm_talking()) { push_pid(0x0C); return; }   // key off / no PCM: one RPM request (paced in obd_loop)
  // RAM batch every 3 s (every 60 s after 5 batches with no answer): header to the PCM (C4 10 F1), reads, header back.
  if (now - last_dmr_ms > (dmr_fail >= 5 ? 60000u : 3000u)) {
    last_dmr_ms = now; dmr_got = false;
    push("ATSHC410F1", "OK", 600, K_HDR);
    for (uint16_t a : {0x1014, 0x0482, 0x0952, 0x1684, 0x13FC, 0x01A4, 0x1088}) push_dmr(a);
    push("ATSH616AF1", "OK", 600, K_HDR);
    push("", "", 0, K_BATCH_END);
    return;
  }
  // Misfire counters every 10 s, where the PCM's monitor runs. Never at full throttle: RPM has to stay fast there.
  mis_update(now);
  if (dmr_fail == 0 && !live.wot && live.rpm > 500 && live.rpm < 2600 && now - last_mis_ms > 10000) {
    last_mis_ms = now;
    push("ATSHC410F1", "OK", 600, K_HDR);
    for (uint16_t a : {0x1500, 0x1508, 0x150C, 0x1510, 0x1514}) push_dmr(a);
    push("ATSH616AF1", "OK", 600, K_HDR);
    return;
  }
  char slot = SLOTS[slot_i]; slot_i = (slot_i + 1) % (sizeof(SLOTS) - 1);
  if (slot == 'L' && dmr_fail < 5) {
    push("ATSHC410F1", "OK", 600, K_HDR); push_dmr(0x01A4); push("ATSH616AF1", "OK", 600, K_HDR);
    return;
  }
  if (slot == 'R') push_pid(0x0C);
  else if (slot == 'M') push_pid(0x0D);
  else if (live.wot) push_pid(WOT_OTHERS[other_i++ % sizeof(WOT_OTHERS)]);
  else push_pid(OTHERS[other_i++ % sizeof(OTHERS)]);
}

void on_reply(const Job& j, Res r) {
  uint32_t now = millis();
  if (r == RS_RESTART) {
    olog("OBD: the adapter restarted by itself (power dip at the board?): \"" + printable(rx, rx_n) + "\". Setting it up again");
    ph = PH_FIND; next_find_ms = now; jq_n = jq_i = 0; return;
  }
  if (r != RS_OK && r != RS_NODATA) { last_bad = r; last_bad_ms = now; strncpy(last_bad_cmd, j.cmd, sizeof(last_bad_cmd) - 1); }
  if (is_bus_fault(r)) bus_fault_run++;
  if (r == RS_TIMEOUT) timeout_run++; else timeout_run = 0;
  switch (j.kind) {
    case K_PID:  if (r == RS_OK) decode_pid((uint8_t)j.arg, rx); break;
    case K_DMR:  if (r == RS_OK && dmr_apply(j.arg, rx)) dmr_got = true;
      if (r == RS_TIMEOUT && timeout_run >= 3) { jq_n = jq_i = 0; hdr_lost = true; }   // adapter gone quiet: check it now, not after the whole batch
      break;
    case K_HDR:
      // A header that didn't take leaves the adapter on the wrong address: drop the rest and put it back.
      // After 3 silences in a row stop repeating it: the adapter may have restarted at another rate, and only plan()'s
      // health check finds that out (repeating it forever left the box silent until a restart).
      if (r != RS_OK) { jq_n = jq_i = 0; if (timeout_run < 3) push("ATSH616AF1", "OK", 600, K_HDR); else hdr_lost = true; }
      break;
    case K_SETUP: break;
    case K_BATCH_END:
      dmr_fail = dmr_got ? 0 : dmr_fail + 1;
      live.imrc_dmr_ok = dmr_got || (live.imrc_dmr_ok && dmr_fail < 5);
      break;
    case K_PROBE:
      if (r == RS_OK) {
        probe_fails = 0;
        if (hdr_lost) { hdr_lost = false; need_resync = true; }   // it answers, but may still be on the PCM's header
        // Echo back on means the adapter lost its setup (restart): set it up again.
        if (!strncmp(rx, "ATI", 3)) { olog("OBD: adapter echo is on again (it restarted), setting it up again"); need_resync = true; }
      } else if (r == RS_TIMEOUT || ++probe_fails >= 2) {   // no answer at all: look for it now
        olog(String("OBD: adapter stopped answering ATI (") + RES_NAME[r] + "), looking for it again");
        ph = PH_FIND; next_find_ms = now; probe_fails = 0; found = false;
      }
      break;
    case K_DTC: {
      int what = j.arg; dtc_req = 0;
      if (what == 1) {
        if (r == RS_OK) { String c = parse_dtcs(rx); ble_evt("dtc:" + (c.length() ? c : String("none"))); Serial.println("OBD codes: " + (c.length() ? c : String("none"))); }
        else ble_evt(String("err:Code read: the PCM didn't answer (") + RES_NAME[r] + ")");
      } else {
        ble_evt(r == RS_OK ? String("msg:Codes cleared. The check engine light goes out; readiness monitors start over.")
                          : String("err:The PCM didn't confirm the clear (") + RES_NAME[r] + ")");
      }
      break;
    }
  }
}

// Status lines for the phone when the PCM starts or stops answering, and a summary of bus faults.
void report_window() {
  uint32_t now = millis();
  if (now - win_ms < 10000) return;
  memcpy(res_last, res_win, sizeof(res_win)); memset(res_win, 0, sizeof(res_win)); win_ms = now;
  uint32_t faults = res_last[RS_BUSERR] + res_last[RS_FBERR] + res_last[RS_DATAERR];
  if (!pcm_talking()) pcm_talking_said = false;
  if (pcm_talking()) {
    if (!pcm_talking_said) { pcm_talking_said = true; pcm_silent_said = false; olog("OBD: PCM answering, " + String(live.obd_hz) + " readings a second"); }
    // v2.4: answers are coming, but far too few. Say whether the adapter was late (timeouts) or the box was.
    static int slow_run = 0;
    uint32_t sent = 0; for (int i = 0; i < RS_N; i++) sent += res_last[i];
    slow_run = res_last[RS_OK] < 60 ? slow_run + 1 : 0;       // normal is 200-350 in 10 s, setup commands included
    if (slow_run == 2 || (slow_run > 2 && slow_run % 6 == 0))
      olog("OBD: PCM readings are slow: " + String(res_last[RS_OK]) + " answers in the last 10 s, " + String(res_last[RS_TIMEOUT]) + " timeouts, " +
           String(res_last[RS_NODATA]) + " NO DATA" + (res_last[RS_TIMEOUT] + res_last[RS_NODATA] + faults > sent / 5 ? "" : ". The adapter answers fine; the box is asking too slowly"));
    if (faults) olog_rl("OBD: " + String(faults) + " bus errors in the last 10 s while the PCM answers (loose pin or wire on OBD pin 2 / 10?)");
  } else if (found) {
    if (faults) {
      olog_rl("OBD: PCM not answering. Last 10 s: " + String(res_last[RS_BUSERR]) + " BUS ERROR, " + String(res_last[RS_FBERR]) + " FB ERROR, " +
              String(res_last[RS_DATAERR]) + " DATA ERROR, " + String(res_last[RS_NODATA]) + " NO DATA. The adapter reports a fault on the bus wires.", 30000);
    } else if (res_last[RS_NODATA] && !pcm_silent_said) {
      pcm_silent_said = true; pcm_talking_said = false;
      olog("OBD: adapter OK, PCM not answering (NO DATA): key off, or the cable is out of the car");
    }
  }
}
}  // namespace

// USB OBD adapter plugged in or out: change links and find the adapter again.
static void sync_link() {
  bool want_usb = usb_obd_ready();
  if (want_usb == on_usb) return;
  on_usb = want_usb; ub_n = ub_i = 0;
  busy = draining = false; jq_n = jq_i = 0; found = false; last_good_ms = 0; timeout_run = bus_fault_run = 0;
  baud = on_usb ? 115200 : 9600;
  if (!on_usb) U.updateBaudRate(9600);
  if (ph != PH_OFF) ph = PH_FIND;
  next_find_ms = millis() + 300; find_gap = 2000; find_fails = 0;
  olog(on_usb ? "OBD: USB OBD adapter plugged in (" + usb_obd_name() + "): the box reads the PCM through it now"
              : String("OBD: the USB OBD adapter dropped off the jack (unplugged, or the ESP32's USB-C power lead came out)"));
}

// ================================================================ public
void obd_begin() {
  for (int& v : mis_last) v = -1;
  mis_checked_last = -1;
  ring = (Ex*)heap_caps_malloc(sizeof(Ex) * RING, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!ring) ring = (Ex*)malloc(sizeof(Ex) * RING);
  U.setRxBufferSize(2048);
  U.begin(9600, SERIAL_8N1, PIN_OBD_RX, PIN_OBD_TX);
  // Wait 1.5 s before the first search so a USB adapter on the jack has time to show up (it is used first).
  baud = 9600; ph = PH_FIND; next_find_ms = millis() + 1500; win_ms = millis();
}

void obd_loop() {
  uint32_t now = millis();
  if (!blocking) sync_link();
  if (now - count_ms >= 1000) { live.obd_hz = good_count; good_count = 0; count_ms = now; }
  if (blocking) return;
  if (ph == PH_OFF) return;
  if (ph == PH_FIND) {
    if ((int32_t)(now - next_find_ms) < 0) return;
    if (find_and_setup()) { ph = PH_RUN; find_fails = 0; find_gap = 2000; jq_n = jq_i = 0; last_probe_ms = millis(); }
    else if (on_usb != usb_obd_ready()) next_find_ms = millis();   // a USB adapter came or went mid-search: switch now
    else {
      find_fails++;
      if (find_fails == 1 || find_fails % 10 == 0)
        olog(on_usb ? "OBD: the USB OBD adapter isn't answering (try " + String(find_fails) + "). It runs on the car's power: "
                      "it must be in the car's OBD port with the key on"
                    : "OBD: no OBD adapter found (try " + String(find_fails) + "). Nothing the box can read is on the USB jack: "
                      "plug the OBDLink's USB into the box's USB-A jack (OBDLink in the car's OBD port, key on), and check "
                      "that the ESP32's USB-C power lead is in");
      find_gap = min<uint32_t>(find_gap * 2, 30000);
      next_find_ms = millis() + find_gap;
    }
    return;
  }
  // PH_RUN
  Res r;
  if (busy) {                       // waiting for the answer (or its timeout)
    if (rx_poll(r)) on_reply(running, r);
    report_window();
    return;
  }
  if (draining) { rx_poll(r); return; }   // a timed-out command was cancelled: wait for its '>'

  // Pace: no gap while the PCM answers; one request a second when it doesn't (key off, or bus faults).
  static uint32_t next_ok = 0;
  if ((int32_t)(now - next_ok) < 0) { report_window(); return; }
  if (jq_i >= jq_n) plan();
  if (jq_i >= jq_n) return;
  running = jobs[jq_i++];
  if (running.kind == K_BATCH_END) { on_reply(running, RS_OK); return; }
  tx(running.cmd, running.want, running.timeout);
  next_ok = now + (pcm_talking() || running.kind != K_PID ? 0 : (bus_fault_run >= 5 ? 1000 : 500));
  report_window();
}

String obd_dtc(bool clear) {
  if (ph != PH_RUN) return "err:The OBD adapter isn't set up yet";
  if (!pcm_talking()) return "err:PCM not talking (key on?)";
  if (clear && !isnan(live.rpm) && live.rpm > 100) return "err:Turn the engine off (key on) to clear codes";
  dtc_req = clear ? 2 : 1;
  return clear ? "msg:Clearing codes..." : "msg:Reading codes...";
}

String obd_mode_text() { return "poll " + String(live.obd_hz) + "/s" + (baud == 115200 ? "" : " " + String(baud)); }
int obd_mode() { return 0; }
bool qh_fresh() { return live.qh_ms && millis() - live.qh_ms < 300; }   // QuarterHorse gives rpm / mph at 50/s

void obd_rescan() { if (!blocking) { ph = PH_FIND; next_find_ms = millis(); find_gap = 2000; } }

void obd_pause(bool off) {
  if (off) { ph = PH_OFF; Serial.println("OBD: polling off (obd on to resume)"); }
  else if (ph == PH_OFF) { ph = found ? PH_RUN : PH_FIND; next_find_ms = millis(); need_resync = found; jq_n = jq_i = 0; Serial.println("OBD: polling on"); }
}

String obd_status() {
  String s = "adapter ";
  if (ph == PH_OFF) s += "(polling off) ";
  if (!found) s += "NOT FOUND";
  else s += adapter_id + " @" + String(baud);
  s += on_usb ? " (USB: " + usb_obd_name() + ")" : String(" (OBD board)");
  s += " | PCM " + (pcm_talking() ? String(live.obd_hz) + "/s" : String("not answering"));
  s += " | last 10 s:";
  bool any = false;
  for (int i = 0; i < RS_N; i++) if (res_last[i]) { s += " " + String(RES_NAME[i]) + " " + String(res_last[i]) + ","; any = true; }
  if (!any) s += " nothing sent"; else s.remove(s.length() - 1);
  if (last_bad_ms) s += " | last problem " + String((millis() - last_bad_ms) / 1000) + " s ago: " + RES_NAME[last_bad] + " on " + last_bad_cmd;
  if (stray_bytes) s += " | " + String(stray_bytes) + " late bytes";
  return s;
}

void obd_dump(int n) {
  if (!ring || !ring_count) { Serial.println("OBD log: empty"); return; }
  n = constrain(n, 1, ring_count);
  Serial.printf("OBD log: last %d of %d exchanges (box time s, ms taken, result, command -> reply [hex])\n", n, ring_count);
  for (int k = n; k >= 1; k--) {
    const Ex& e = ring[(ring_head - k + RING) % RING];
    Serial.printf("%9.2f %5u ms  %-12s %-12s -> \"%s\"  [%s]\n", e.at / 1000.0f, e.ms, RES_NAME[e.res], e.cmd,
                  printable(e.rep, e.n).c_str(), hexdump(e.rep, e.n).c_str());
    esp_task_wdt_reset();
  }
  Serial.print("Totals since power-up:");
  for (int i = 0; i < RS_N; i++) if (res_total[i]) Serial.printf(" %s %u,", RES_NAME[i], (unsigned)res_total[i]);
  Serial.println();
}

// Read-only filter for typed commands: adapter info / settings, and PCM reads only.
static bool raw_allowed(const String& c, String& why) {
  if (c.startsWith("AT")) {
    if (c.startsWith("ATPP") || c.startsWith("ATBR")) { why = "changes the adapter's saved settings or baud rate"; return false; }
    return true;
  }
  if (c.startsWith("ST")) {
    if (c == "STI" || c == "STDI" || c.startsWith("STPR") || c == "STVR") return true;
    why = "only STI, STDI, STPR(S), STVR are allowed"; return false;
  }
  for (char ch : c) if (!isxdigit((unsigned char)ch)) { why = "not hex"; return false; }
  if (c.length() < 2) { why = "too short"; return false; }
  String sv = c.substring(0, 2);
  if (sv == "01" || sv == "02" || sv == "03" || sv == "07" || sv == "09" || sv == "22" || sv == "23") return true;
  why = "service " + sv + " is not a read (the box never writes to the PCM)"; return false;
}

String obd_raw(const String& cmd_in, uint16_t timeout_ms) {
  String c = cmd_in; c.replace(" ", ""); c.toUpperCase();
  String why;
  if (!raw_allowed(c, why)) return "refused (" + why + "): " + c;
  if (blocking) return "busy (another test is running)";
  blocking = true;
  String t; Res r = xfer(c.c_str(), "", timeout_ms, &t);
  blocking = false;
  // Whatever was typed (header, protocol, echo...), the setup list goes out again before polling goes on.
  need_resync = true; jq_n = jq_i = 0;
  if (c == "ATZ" || c == "ATWS" || c == "ATD") { if (ph == PH_RUN) { ph = PH_FIND; next_find_ms = millis(); } }
  return String(RES_NAME[r]) + " in " + String(ring_count ? ring[(ring_head - 1 + RING) % RING].ms : 0) + " ms: \"" + t + "\"  [" + hexdump(rx, rx_n, 64) + "]";
}

// ---------------------------------------------------------------- self-tests
namespace {
int t_pass = 0, t_fail = 0;
String last_text;
Res step(const char* label, const char* cmd, const char* wanted, uint16_t timeout, bool must, const char* expect_text) {
  String t; uint32_t t0 = millis();
  Res r = xfer(cmd, wanted, timeout, &t);
  last_text = t;
  bool ok = (r == RS_OK);
  if (must) { if (ok) t_pass++; else t_fail++; }
  test_say(String(must ? (ok ? "PASS " : "FAIL ") : "info ") + label + ": " + cmd + " -> \"" + t + "\" [" + hexdump(rx, rx_n, 32) + "] " +
           RES_NAME[r] + ", " + String(millis() - t0) + " ms" + (ok || !expect_text ? String("") : String("  (expected ") + expect_text + ")"));
  return r;
}
}  // namespace

bool obd_test(const String& which) {
  if (blocking) { test_say("FAIL obd test: another test is running"); return false; }
  sync_link();
  Phase before = ph;
  ph = PH_OFF;                       // no polling in between
  t_pass = t_fail = 0;
  bool board = which == "board";
  if (board && usb_obd_ready()) {
    test_say("info: the OBD adapter on the USB jack runs on the car's power, so the board test (cable out of the car) doesn't apply to it. "
             "Running the car test instead.");
    board = false;
  }
  test_say(board ? "=== OBD BOARD TEST (OBD cable OUT of the car, box powered from the car) ==="
                 : "=== OBD CAR TEST (OBD cable IN the car, key on, engine running is best) ===");
  // 1. Find the adapter (fresh: ATZ + setup at 9600, no 115200 switch so every byte is plain to see).
  bool was_safe = settings.obd_safe; settings.obd_safe = true;
  bool ok = find_and_setup();
  settings.obd_safe = was_safe;
  if (!ok) {
    t_fail++;
    test_say(on_usb ? "FAIL adapter: the OBD adapter on the USB jack doesn't answer ATI at any baud rate. It runs on the car's power: "
                      "it must be in the car's OBD port with the key on. Nothing else can be tested."
                    : "FAIL adapter: no OBD adapter found. Nothing the box can read is on the USB jack: plug the OBDLink's USB "
                      "into the box's USB-A jack (OBDLink in the car's port, key on) and check that the ESP32's USB-C power "
                      "lead is in. No serial OBD board answered on GPIO17/18 either. Nothing else can be tested.");
    test_say("RESULT: 0 passed, 1 failed");
    ph = PH_FIND; next_find_ms = millis() + 2000;
    return false;
  }
  blocking = true;
  t_pass++;
  test_say("PASS adapter (" + String(link_name()) + "): " + adapter_id + (stn_id.length() ? " / " + stn_id : String("")) + " at " + String(baud) + " baud, setup commands answered OK");
  step("adapter hardware id", "STDI", "", 600, false, nullptr);
  step(on_usb ? "car battery at the OBD port (12-14.5 V)" : "adapter pin 9 volts (pin 9 is cut on this cable, ~0.5 V is normal)", "ATRV", "", 600, false, nullptr);
  step("protocol J1850 PWM", "ATSP1", "OK", 1000, true, "OK");
  if (board) {
    // Nothing on the bus: a healthy board sends the request, hears its own frame on its bus pins and waits for
    // answers that never come = NO DATA. BUS ERROR / FB ERROR here means the board's own bus circuit is faulty.
    Res r = step("PWM request with nothing connected", "0100", "", 6000, false, nullptr);
    if (r == RS_NODATA) { t_pass++; test_say("PASS PWM: NO DATA with the cable out = the board's bus driver and receiver work"); }
    else if (is_bus_fault(r)) { t_fail++; test_say(String("FAIL PWM: ") + RES_NAME[r] + " with NOTHING connected = the OBD board's bus circuit is faulty (replace the board)"); }
    else if (strstr(last_text.c_str(), "41") ) { t_fail++; test_say("FAIL PWM: got an answer, so the cable is still in the car. Unplug it from the car and run the test again"); }
    else { t_fail++; test_say(String("FAIL PWM: unexpected answer (") + RES_NAME[r] + ")"); }
    step("protocol J1850 VPW (info only)", "ATSP2", "OK", 1000, false, nullptr);
    Res v = step("VPW request with nothing connected (info only)", "0100", "", 6000, false, nullptr);
    if (v == RS_NODATA) test_say("info VPW: NO DATA (healthy)"); else test_say(String("info VPW: ") + RES_NAME[v]);
    step("back to PWM", "ATSP1", "OK", 1000, true, "OK");
  } else {
    step("headers on (shows who answers)", "ATH1", "OK", 1000, true, "OK");
    Res r = step("PCM supported-PIDs (headers on: 41 6B 10 = PCM)", "0100", "4100", 6000, true, "41 00 ... from the PCM");
    if (is_bus_fault(r)) test_say(String("     ") + RES_NAME[r] + " in the car but NO DATA with the cable out (board test) = car side: OBD port pins 2/10, cable seating, or the PCM's bus");
    if (r == RS_NODATA) test_say("     NO DATA = nothing answered: key on? PCM fuse? OBD pins 2/10 reach the PCM?");
    step("headers off", "ATH0", "OK", 1000, true, "OK");
    if (step("RPM", "010C1", "410C", 1500, true, "41 0C ..") == RS_OK) {
      const char* p = strstr(last_text.c_str(), "410C"); if (p) test_say("     RPM = " + String((hexb(p + 4) * 256 + hexb(p + 6)) / 4.0f, 0));
    }
    if (step("speed", "010D1", "410D", 1500, true, "41 0D ..") == RS_OK) {
      const char* p = strstr(last_text.c_str(), "410D"); if (p) test_say("     mph = " + String(hexb(p + 4) * 0.621371f, 1));
    }
    if (step("coolant", "01051", "4105", 1500, true, "41 05 ..") == RS_OK) {
      const char* p = strstr(last_text.c_str(), "4105"); if (p) test_say("     coolant F = " + String((hexb(p + 4) - 40) * 1.8f + 32, 0));
    }
    step("throttle", "01111", "4111", 1500, true, "41 11 ..");
    // PCM RAM reads (mode 23) need the PCM's own address in the header.
    step("header to the PCM", "ATSHC410F1", "OK", 1000, true, "OK");
    if (step("wideband (PCM RAM 0x01A4)", "230001A41", "6301A4", 1500, true, "63 01 A4 ....") == RS_OK) {
      uint8_t b[4]; if (decode_dmr(last_text.c_str(), 0x01A4, b)) test_say("     wideband volts at the PCM = " + String((b[0] | (b[1] << 8)) / 12800.0f, 3));
    }
    if (step("battery (PCM RAM 0x1088)", "230010881", "631088", 1500, true, "63 10 88 ....") == RS_OK) {
      uint8_t b[4]; if (decode_dmr(last_text.c_str(), 0x1088, b)) test_say("     battery volts at the PCM = " + String(b[0] / 16.0f, 2));
    }
    step("fan / A/C / IMRC flags (PCM RAM 0x1014)", "230010141", "631014", 1500, true, "63 10 14 ....");
    step("header back to broadcast", "ATSH616AF1", "OK", 1000, true, "OK");
    Res d = step("trouble codes (read only)", "03", "43", 4000, false, nullptr);
    if (d == RS_OK) { String c = parse_dtcs(rx); test_say("     codes: " + (c.length() ? c : String("none"))); }
  }
  test_say("RESULT: " + String(t_pass) + " passed, " + String(t_fail) + " failed");
  blocking = false;
  // Back to normal polling (fresh setup, 115200 unless safe mode).
  ph = (before == PH_OFF) ? PH_OFF : PH_FIND; next_find_ms = millis() + 500;
  return t_fail == 0;
}
