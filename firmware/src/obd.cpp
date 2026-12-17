// PCM link through the SparkFun OBD-II UART board (STN1110, ELM327 commands) on SAE J1850 PWM. Read-only.
//
// Speed-ups (Dec 13 2026):
//  - The adapter is switched from 9600 to 115200 baud after setup (STBR handshake, falls back to 9600 by itself
//    if anything goes wrong), so the serial line is no longer the bottleneck.
//  - Every request ends in "1" (e.g. "010C1"): the adapter returns as soon as the PCM answers instead of waiting
//    for more answers. ATAT2 = aggressive adaptive timing.
//  - Polling: RPM every other request, the rest rotate.
//  - Streaming ("rapid packets", Ford CRAI8 sec 5.1.6.2 / 5.1.6.23): the box asks the PCM to send five 5-byte
//    packets of RAM on its own (mode 2C defines a packet, mode 2A 04 starts them, two packets every 10 ms),
//    then just listens (ATMA). Each packet arrives ~40 times a second, RPM included. If the PCM doesn't
//    stream, the box falls back to polling. Mode 2C only fills the PCM's diagnostic packet table in RAM.
//  - live.obd_hz = PCM readings per second (answers when polling, packets when streaming).
//
// Polling also reads PCM RAM with mode 23 about once a second for the IMRC (header C4 10 F1 to the PCM).
#include "box.h"
#include <esp_task_wdt.h>

namespace {
HardwareSerial& obd = Serial1;
// Waits inside the adapter reset keep Bluetooth going (phone buttons, live frames) instead of freezing the box.
void obd_wait(uint32_t ms) {
  static bool in_wait = false;
  uint32_t t = millis();
  if (in_wait) { delay(ms); return; }
  in_wait = true;
  while (millis() - t < ms) { esp_task_wdt_reset(); ble_loop(); delay(5); }
  in_wait = false;
}
enum class St { Reset, Init, Baud, HdrTest, Idle, Waiting, RapidSetup, Stream, Stopping, Dtc };
enum class Mode { Poll, Stream };
St st = St::Reset;
Mode mode = Mode::Poll;
String rx;
uint32_t sent_ms = 0, st_ms = 0;
int init_step = 0;
int dbg_left = 40;
int fast_misses = 0; bool slow_now = false;   // automatic fallback to the slow link this power-up
String last_cmd;
uint32_t init_done_ms = 0;
uint32_t fast_baud = 0;            // 0 = still at the base rate
uint32_t base_baud = 9600;         // rate the adapter answers at after reset (found by baud_scan)
bool scanned = false;
uint32_t count = 0, count_ms = 0;  // readings in the current second
int rapid_fails = 0;               // stream setups that got nothing
bool rapid_off = false;            // gave up on streaming until the next reset
uint32_t last_pkt_ms = 0, stream_start_ms = 0;
int rapid_step = 0;
// Trouble codes: 1 = read (mode 03), 2 = clear (mode 04). Streaming is paused for it and set up again after.
int dtc_req = 0, dtc_step = 0;
String dtc_cmds[5]; int n_dtc = 0;

// IMRC + status flags memory reads (polling mode): header to the PCM, reads, header back to broadcast.
const char* DMR_STEPS[] = {"ATSHC410F1", "230010141", "230004821", "230009521", "230013FC1", "230001A41", "230010881", "ATSH616AF1"};
constexpr int N_DMR = sizeof(DMR_STEPS) / sizeof(DMR_STEPS[0]);
// Full batch (every 3 s) and a quick wideband-only read (every few polls) over the same step table.
// ATSH lines only change the adapter's header (no bus traffic), so the quick read costs one bus request.
const int8_t SEQ_FULL[] = {0, 1, 2, 3, 4, 5, 6, 7};
const int8_t SEQ_WB[]   = {0, 5, 7};
// When the PCM answers mode 01 on its own address (header C4 10 F1, checked once after setup), the box keeps
// that header for everything and the memory reads need no header switches: the wideband is one request.
const int8_t SEQ_FULL_P[] = {1, 2, 3, 4, 5, 6};
const int8_t SEQ_WB_P[]   = {5};
bool phys_hdr = false;     // true = header C4 10 F1 for all requests
int hdr_step = 0;
String post_cmd;           // one follow-up command after the current reply (header back after stopping packets)
const int8_t* dmr_seq = SEQ_FULL; int dmr_len = sizeof(SEQ_FULL); int dmr_pos = 0;
int dmr_step = -1;
uint32_t last_dmr = 0;
int dmr_fail = 0;
bool dmr_got = false;

const char* INIT_CMDS[] = {"ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATAT2", "ATSP1", "01001"};
constexpr int N_INIT = sizeof(INIT_CMDS) / sizeof(INIT_CMDS[0]);
// Polling order: R = RPM, M = speed, L = wideband (PCM memory read), O = the next of the others.
// RPM and speed each get 3 of every 9 requests, the wideband 2, everything else shares 1.
const char SLOTS[] = "RMLRMLRMO";
constexpr int N_SLOTS = sizeof(SLOTS) - 1;
const uint8_t OTHERS[] = {0x11, 0x10, 0x11, 0x04, 0x11, 0x0E, 0x11, 0x05, 0x0F, 0x06, 0x07, 0x08, 0x09, 0x14, 0x18};
constexpr int N_OTHERS = sizeof(OTHERS);
const uint8_t WOT_OTHERS[] = {0x11, 0x10, 0x0E};
int other_i = 0;
int poll_slot = 0;
uint8_t pending_pid = 0;

// Rapid packets: {RAM address, length} x up to 5 bytes per packet. Words are little endian.
// 0x1120-0x113F is the PCM's own OBD mode 1 snapshot (already in OBD units); 0x1131/0x1134 = front O2s
// (checked against the HEGO registers in the Dec 5 RAM logs, r = 0.94 / 0.92).
struct Field { uint16_t addr; uint8_t len; };
const Field PKT[][5] = {
  {{0x1302, 2}, {0x1205, 1}, {0x112E, 1}, {0x1122, 1}},              // rpm x4, speed 0.5 mph, TP, load
  {{0x1120, 2}, {0x1139, 1}, {0x1124, 1}, {0x113A, 1}},              // MAF g/s x100, spark, ECT, IAT
  {{0x0482, 2}, {0x1016, 1}, {0x1017, 1}, {0x1131, 1}},              // IMRC position, flags, flags, O2 bank 1
  {{0x1126, 1}, {0x1128, 1}, {0x112A, 1}, {0x112C, 1}, {0x1134, 1}}, // trims, O2 bank 2
  {{0x0952, 1}, {0x0954, 1}, {0x13FC, 1}, {0x13FD, 1}, {0x1088, 1}}, // IMRC faults, knock counters (1f+), PCM battery
  {{0x01A4, 2}},                                                     // IEGR register = the AEM wideband as the PCM reads it
};
constexpr int N_PKT = sizeof(PKT) / sizeof(PKT[0]);
String rapid_cmds[40];
int n_rapid = 0;

void send(const String& s) {
  while (obd.available()) obd.read();
  rx = "";
  obd.print(s); obd.print('\r');
  last_cmd = s;
  sent_ms = millis();
}

// OBD status lines go to the serial log and to the phone (its error list), so a failing link can be read in the car.
void olog(const String& s) { Serial.println(s); ble_evt("obd:" + s); }

void dbg(String r) {
  if (dbg_left <= 0) return;
  dbg_left--;
  String hx; for (int i = 0; i < (int)r.length() && i < 12; i++) { char b[4]; snprintf(b, sizeof b, "%02X ", (uint8_t)r[i]); hx += b; }
  r.replace("\r", "|");
  olog("OBD " + last_cmd + " -> " + (r.length() ? r + "  [" + hx + "]" : String("(nothing)")));
}

int hexb(const String& s, int i) { return strtol(s.substring(i, i + 2).c_str(), nullptr, 16); }

void got_reading() { live.obd_ok_ms = millis(); count++; }

void flags_1016(uint8_t f16, uint8_t f17) {
  live.imrc_cmd = (f16 >> 4) & 1;
  live.fan_lo = (f16 >> 2) & 1; live.fan_hi = (f16 >> 3) & 1; live.ac = f17 & 1;
  live.pcm_flags_ms = millis();
}

uint32_t iegr_reads = 0;
void iegr_raw(uint16_t raw) {
  float v = raw / 12800.0f;
  live.wb_pcm_v = v; iegr_reads++;
  if (iegr_reads <= 5) Serial.printf("OBD: PCM wideband input (IEGR 0x01A4) = %.3f V\n", v);
  wb_from_pcm(v, 1);
}

void imrc_word(uint16_t raw) {
  live.imrc_v = raw * 5.0f / 65536.0f;
  live.imrc_pos = (raw >= 0x3200) ? 0 : (raw >= 0x1900 && raw <= 0x2D00) ? 1 : 2;
  live.imrc_ok_ms = millis();
}

bool qh_fresh() { return live.qh_ms && millis() - live.qh_ms < 300; }   // QuarterHorse already gives rpm/mph at 50/s

void decode(uint8_t pid, const String& r) {
  char key[5]; snprintf(key, sizeof key, "41%02X", pid);
  int p = r.indexOf(key);
  if (p < 0) return;
  p += 4;
  if ((int)r.length() < p + 2) return;
  int A = hexb(r, p), B = ((int)r.length() >= p + 4) ? hexb(r, p + 2) : 0;
  got_reading();
  switch (pid) {
    case 0x0C: if (!qh_fresh()) live.rpm = (A * 256 + B) / 4.0f; break;
    case 0x0D: if (!qh_fresh()) { live.mph = A * 0.621371f; live.mph_ms = millis(); } break;
    case 0x10: live.maf_gs = (A * 256 + B) / 100.0f; break;
    case 0x11: live.tp_pct = A * 100.0f / 255.0f; break;
    case 0x04: live.load_pct = A * 100.0f / 255.0f; break;
    case 0x0E: live.spark_deg = A / 2.0f - 64.0f; break;
    case 0x05: live.ect_f = (A - 40) * 1.8f + 32; break;
    case 0x0F: live.iat_f = (A - 40) * 1.8f + 32; break;
    case 0x06: live.stft1 = (A - 128) * 100.0f / 128.0f; break;
    case 0x07: live.ltft1 = (A - 128) * 100.0f / 128.0f; break;
    case 0x08: live.stft2 = (A - 128) * 100.0f / 128.0f; break;
    case 0x09: live.ltft2 = (A - 128) * 100.0f / 128.0f; break;
    case 0x14: live.o2b1 = A / 200.0f; break;
    case 0x18: live.o2b2 = A / 200.0f; break;
  }
}

// Mode 23 reply (CRAI8 Report_dmr_data): 63 <addr hi> <addr lo> <4 bytes starting at that address>.
bool decode_dmr(const String& r, uint16_t addr, uint8_t* out) {
  char key[7]; snprintf(key, sizeof key, "63%04X", addr);
  int p = r.indexOf(key);
  if (p < 0 || (int)r.length() < p + 6 + 8) return false;
  for (int i = 0; i < 4; i++) out[i] = hexb(r, p + 6 + 2 * i);
  return true;
}

void dmr_reply(int step, const String& r) {
  uint8_t b[4];
  if (step == 1 && decode_dmr(r, 0x1014, b)) { flags_1016(b[2], b[3]); dmr_got = true; count++; }
  if (step == 2 && decode_dmr(r, 0x0482, b)) { imrc_word(b[0] | (b[1] << 8)); dmr_got = true; count++; }
  if (step == 3 && decode_dmr(r, 0x0952, b)) { live.imrc_fault = ((b[0] >> 7) & 1) | (((b[2] >> 7) & 1) << 1); dmr_got = true; count++; }
  if (step == 4 && decode_dmr(r, 0x13FC, b)) { live.knock_all = b[0]; live.knock_ctl = b[1]; dmr_got = true; count++; }
  // Register 0x01A4 = IEGR input, where the AEM wideband is wired into the PCM (V = raw / 12800). Untested over OBD.
  if (step == 5 && decode_dmr(r, 0x01A4, b)) { iegr_raw(b[0] | (b[1] << 8)); count++; }
  // 0x1088 = battery volts x16 as the PCM reads them (no box tap needed)
  if (step == 6 && decode_dmr(r, 0x1088, b)) {
    live.pcm_vbat = b[0] / 16.0f; live.pcm_vbat_ms = millis(); count++;
    if (live.pcm_vbat > 5.0f && live.pcm_vbat < 17.0f) live.vbat = live.pcm_vbat;   // show it right away
    static int vb_logs = 0; if (vb_logs < 3) { vb_logs++; Serial.printf("OBD: PCM battery (0x1088) = %.2f V\n", live.pcm_vbat); }
  }
}

// One streamed packet: "6A" <packet number> <5 data bytes> (headers off).
void decode_packet(const String& line) {
  const int p = 0;
  if (!line.startsWith("6A") || (int)line.length() < 14) return;
  int pk = hexb(line, p + 2);
  if (pk < 1 || pk > N_PKT) return;
  uint8_t d[5];
  for (int i = 0; i < 5; i++) d[i] = hexb(line, p + 4 + 2 * i);
  last_pkt_ms = millis();
  got_reading();
  switch (pk) {
    case 1:
      if (!qh_fresh()) { live.rpm = (d[0] | (d[1] << 8)) / 4.0f; live.mph = d[2] * 0.5f; live.mph_ms = millis(); }
      live.tp_pct = d[3] * 100.0f / 255.0f; live.load_pct = d[4] * 100.0f / 255.0f; break;
    case 2:
      live.maf_gs = (d[0] | (d[1] << 8)) / 100.0f; live.spark_deg = d[2] / 2.0f - 64.0f;
      live.ect_f = (d[3] - 40) * 1.8f + 32; live.iat_f = (d[4] - 40) * 1.8f + 32; break;
    case 3:
      imrc_word(d[0] | (d[1] << 8)); flags_1016(d[2], d[3]); live.o2b1 = d[4] / 200.0f;
      live.imrc_dmr_ok = true; break;
    case 4:
      live.stft1 = (d[0] - 128) * 100.0f / 128.0f; live.ltft1 = (d[1] - 128) * 100.0f / 128.0f;
      live.stft2 = (d[2] - 128) * 100.0f / 128.0f; live.ltft2 = (d[3] - 128) * 100.0f / 128.0f;
      live.o2b2 = d[4] / 200.0f; break;
    case 5:
      live.imrc_fault = ((d[0] >> 7) & 1) | (((d[1] >> 7) & 1) << 1);
      live.knock_all = d[2]; live.knock_ctl = d[3]; live.pcm_vbat = d[4] / 16.0f; live.pcm_vbat_ms = millis(); break;
    case 6:
      iegr_raw(d[0] | (d[1] << 8)); break;
  }
}

void build_rapid_cmds() {
  n_rapid = 0;
  rapid_cmds[n_rapid++] = "ATSHC410F1";
  for (int k = 0; k < N_PKT; k++) {
    int pos = 1;
    for (int j = 0; j < 5 && PKT[k][j].len; j++) {
      const Field& f = PKT[k][j];
      char c[20];
      // 2C <packet> <type 2 = RAM | position | length> 00 <addr hi> <addr lo>, "1" = one answer
      snprintf(c, sizeof c, "2C%02X%02X00%02X%02X1", k + 1, (2 << 6) | (pos << 3) | f.len, f.addr >> 8, f.addr & 0xFF);
      rapid_cmds[n_rapid++] = c;
      pos += f.len;
    }
  }
  // REQUEST_RAPID_PACKET takes at most 5 packet numbers (2A, rate, 5 packets = the 7 data bytes of a J1850
  // frame). Asking for 6 in one message was invalid, so the PCM never started sending. Rate 04 = Type 'A':
  // 2 packets every 10 ms, cycling through all requested packets (~30 per second each for 6 packets).
  rapid_cmds[n_rapid++] = "2A0401020304051";   // trailing 1 = wait for one reply
  if (N_PKT > 5) rapid_cmds[n_rapid++] = "2A04061";
}

// Find the rate the adapter answers at: ATI at each common rate, logged raw (text + hex) for diagnosis.
// Picks the first rate whose reply has "ELM" or "STN". Keeps 9600 if none does.
void baud_scan() {
  const uint32_t R[] = {9600, 38400, 115200, 19200, 57600, 230400};
  for (uint32_t r : R) {
    esp_task_wdt_reset();   // a full scan takes ~2.5 s: don't let the 5 s watchdog restart the box (and drop the phone)
    obd.updateBaudRate(r); obd_wait(20);
    while (obd.available()) obd.read();
    obd.print("\rATI\r"); obd.flush();
    String got; uint32_t t = millis();
    while (millis() - t < 400 && got.indexOf('>') < 0) { if (obd.available()) got += (char)obd.read(); else obd_wait(2); }
    String hx; for (int i = 0; i < (int)got.length() && i < 16; i++) { char b[4]; snprintf(b, sizeof b, "%02X ", (uint8_t)got[i]); hx += b; }
    String txt = got; txt.replace("\r", "|"); txt.replace("\n", "");
    olog("OBD baud scan " + String(r) + " -> " + (got.length() ? txt + "  [" + hx + "]" : String("(nothing)")));
    if (got.indexOf("ELM") >= 0 || got.indexOf("STN") >= 0 || got.indexOf("STOPPED") >= 0 || got.indexOf('>') >= 0) {
      base_baud = r; olog("OBD: adapter answers at " + String(r)); return;
    }
  }
  base_baud = 9600; obd.updateBaudRate(9600);
  olog("OBD: no clean answer at any rate (wiring, ground or a damaged adapter)");
}

// Adapter to 115200 baud. STBR: adapter says OK at 9600, switches, sends its ID at the new rate and waits
// ~75 ms for a carriage return from us; without it, it goes back to 9600 by itself.
bool switch_baud() {
  const uint32_t B = 115200;
  while (obd.available()) obd.read();
  obd.print("STBR 115200\r");
  String r; uint32_t t = millis();
  while (millis() - t < 300 && r.indexOf("OK") < 0 && r.indexOf('?') < 0) { if (obd.available()) r += (char)obd.read(); }
  if (r.indexOf("OK") < 0) { olog("OBD: adapter refused 115200 (" + r + "), staying at 9600"); return false; }
  obd.flush(); obd.updateBaudRate(B);
  r = ""; t = millis();
  while (millis() - t < 200) {
    if (obd.available()) { char c = obd.read(); r += c; if (c == '\r' && r.length() > 3) break; }
  }
  obd.print('\r');
  String r2; t = millis();
  while (millis() - t < 300 && r2.indexOf('>') < 0) { if (obd.available()) r2 += (char)obd.read(); }
  if (r2.indexOf("OK") >= 0 || r2.indexOf('>') >= 0) { fast_baud = B; olog("OBD: adapter at 115200 baud"); return true; }
  obd.updateBaudRate(base_baud); delay(150); obd.print('\r'); delay(50);
  while (obd.available()) obd.read();
  olog("OBD: 115200 handshake failed, back to 9600");
  return false;
}

void request_next() {
  uint32_t gap = dmr_fail >= 5 ? 60000u : 3000u;   // the memory-read batch (7 steps) every 3 s leaves the link to RPM & co.
  if (dmr_step < 0 && millis() - last_dmr > gap && live.obd_ok_ms) {
    if (phys_hdr) { dmr_seq = SEQ_FULL_P; dmr_len = sizeof(SEQ_FULL_P); } else { dmr_seq = SEQ_FULL; dmr_len = sizeof(SEQ_FULL); }
    dmr_pos = 0; dmr_step = dmr_seq[0]; dmr_got = false;
  }
  char slot = SLOTS[poll_slot];
  if (dmr_step < 0) poll_slot = (poll_slot + 1) % N_SLOTS;
  if (dmr_step < 0 && slot == 'L') {
    if (live.obd_ok_ms && dmr_fail < 5) {
      if (phys_hdr) { dmr_seq = SEQ_WB_P; dmr_len = sizeof(SEQ_WB_P); } else { dmr_seq = SEQ_WB; dmr_len = sizeof(SEQ_WB); }
      dmr_pos = 0; dmr_step = dmr_seq[0];
    } else slot = 'O';
  }
  if (dmr_step >= 0) { send(DMR_STEPS[dmr_step]); pending_pid = 0; st = St::Waiting; return; }
  if (slot == 'R') pending_pid = 0x0C;
  else if (slot == 'M') pending_pid = 0x0D;
  else if (live.wot) pending_pid = WOT_OTHERS[other_i++ % sizeof(WOT_OTHERS)];
  else { pending_pid = OTHERS[other_i % N_OTHERS]; other_i++; }
  char c[8]; snprintf(c, sizeof c, "01%02X1", pending_pid);
  send(c);
  st = St::Waiting;
}

// "43" frames carry 3 codes each (2 bytes per code, 0000 = empty).
String parse_dtcs(const String& r) {
  String out; int a = 0;
  while (a < (int)r.length()) {
    int b = r.indexOf('\r', a); if (b < 0) b = r.length();
    String ln = r.substring(a, b); a = b + 1;
    int p = ln.indexOf("43"); if (p != 0 || ln.length() < 6) continue;
    for (int i = 2; i + 4 <= (int)ln.length(); i += 4) {
      int hi = hexb(ln, i), lo = hexb(ln, i + 2); if (!hi && !lo) continue;
      char c[7]; snprintf(c, sizeof c, "%c%d%X%02X", "PCBU"[hi >> 6], (hi >> 4) & 3, hi & 0xF, lo);
      if (out.indexOf(c) < 0) { if (out.length()) out += ','; out += c; }
    }
  }
  return out;
}

void start_dtc() {
  n_dtc = 0;
  if (mode == Mode::Stream) { dtc_cmds[n_dtc++] = "2A0001020304051"; dtc_cmds[n_dtc++] = "2A00061"; }   // stop the packets so the answer isn't buried
  dtc_cmds[n_dtc++] = "ATSH616AF1";
  dtc_cmds[n_dtc++] = dtc_req == 2 ? "04" : "03";
  mode = Mode::Poll; dtc_step = 0; send(dtc_cmds[0]); st = St::Dtc;
}

void start_rapid() { build_rapid_cmds(); rapid_step = 0; send(rapid_cmds[0]); st = St::RapidSetup; st_ms = millis(); }

void rapid_failed(const char* why) {
  rapid_fails++;
  olog(String("OBD: PCM streaming didn't start (") + why + "), polling instead");
  if (rapid_fails >= 1) rapid_off = true;   // CDAN4 confirms the defines but never sends packets: one try is enough
  mode = Mode::Poll;
  // Tell the PCM to stop any packets it may be sending (rate 00 = stop): a PCM still streaming on its own
  // would crowd out every polled answer (PCM 0/s). The header for polling goes right after.
  // Same 5-packet limit as the start request: packets 1-5, then 6.
  send("2A0001020304051"); post_cmd = String("2A00061|") + (phys_hdr ? "ATSHC410F1" : "ATSH616AF1"); st = St::Waiting; pending_pid = 0;
}
}  // namespace

void obd_begin() {
  obd.begin(9600, SERIAL_8N1, PIN_OBD_RX, PIN_OBD_TX);
  obd.setRxBufferSize(2048);
  st = St::Reset;
}

String obd_mode_text() {
  return String(mode == Mode::Stream ? "stream " : "poll ") + String(live.obd_hz) + "/s" + (fast_baud ? "" : " 9600");
}
int obd_mode() { return mode == Mode::Stream ? 1 : 0; }
void obd_rescan() { scanned = false; st = St::Reset; }
void obd_stream_retry() { rapid_off = false; rapid_fails = 0; }

void obd_loop() {
  uint32_t now = millis();
  if (now - count_ms >= 1000) { live.obd_hz = count; count = 0; count_ms = now; }

  if (st == St::Stream) {
    // Listening: one line per packet.
    while (obd.available()) {
      char ch = (char)obd.read();
      if (ch == '\r' || ch == '\n') {
        if (rx.length()) {
          rx.toUpperCase();
          // Test aid: the first 30 lines heard while streaming go to the log as-is, decoded or not.
          static int raw_logs = 0; if (raw_logs < 30) { raw_logs++; olog("OBD stream line: " + rx); }
          decode_packet(rx);
        }
        rx = "";
      }
      else if (ch == '>') { send("ATMA"); rx = ""; }   // adapter stopped listening (buffer full): listen again
      else if (ch != ' ') rx += ch;
      if (rx.length() > 64) rx = "";
    }
    if (dtc_req) { obd.print('\r'); st = St::Stopping; st_ms = now; rx = ""; last_pkt_ms = stream_start_ms + 1; return; }
    if (now - last_pkt_ms > 1500) {       // stream stopped (key off, PCM reset): stop listening, set it up again
      olog("OBD: stream stopped, restarting");
      obd.print('\r'); st = St::Stopping; st_ms = now; rx = "";
    }
    return;
  }

  while (obd.available()) {
    char ch = (char)obd.read();
    if (ch != ' ' && ch != '\n') rx += ch;
  }
  bool prompt = rx.indexOf('>') >= 0;

  switch (st) {
    case St::Reset:
      // The adapter keeps its 12 V while the box restarts, so it can still be at 115200 and still streaming
      // (ATMA). A bare CR stops the stream ("STOPPED >"); only then will it take ATZ, which puts it back to 9600.
      for (uint32_t r : {115200u, 9600u}) {
        obd.updateBaudRate(r); obd_wait(10);
        obd.print('\r'); obd.flush(); obd_wait(150);
        while (obd.available()) obd.read();
        obd.print("ATZ\r"); obd.flush(); obd_wait(r == 115200u ? 50 : 30);
      }
      esp_task_wdt_reset();
      obd_wait(1000);                                   // ATZ: ~1 s before it answers again
      esp_task_wdt_reset();
      obd.updateBaudRate(9600); while (obd.available()) obd.read();
      fast_baud = 0; mode = Mode::Poll; live.obd_ok_ms = 0;
      if (!scanned) {                                // once per power-up
        baud_scan(); scanned = true;
        if (base_baud != 9600) {                     // found it at another rate (left over from streaming): reset it to 9600
          obd.updateBaudRate(base_baud); obd.print('\r'); obd.flush(); obd_wait(150); while (obd.available()) obd.read();
          obd.print("ATZ\r"); obd.flush(); esp_task_wdt_reset(); obd_wait(1200); esp_task_wdt_reset();
          baud_scan();
        }
      }
      obd.updateBaudRate(base_baud);
      // rapid_off / rapid_fails are NOT cleared here: a PCM that refused streaming once keeps polling until the
      // box restarts or the phone asks again ("obd stream"). Clearing them looped define -> no packets -> reset.
      init_step = 0; init_done_ms = 0; send(INIT_CMDS[0]); st = St::Init; break;
    case St::Init:
      if (prompt || now - sent_ms > (init_step == 0 ? 2500u : 6000u)) {
        dbg(rx);
        if (++init_step >= N_INIT) { st = St::Baud; init_done_ms = now; break; }
        send(INIT_CMDS[init_step]);
      }
      break;
    case St::Baud:
      if (base_baud >= 115200) fast_baud = base_baud;
      else if (!fast_baud && !settings.obd_safe && !slow_now) switch_baud();
      rx = ""; phys_hdr = false;
      // One-header test only when the experimental fast modes are on: plain broadcast polling is the proven path.
      if (settings.obd_safe || !settings.obd_stream) { st = St::Idle; break; }
      hdr_step = 0; send("ATSHC410F1"); st = St::HdrTest; break;
    case St::HdrTest:
      // Does the PCM answer mode 01 on its own address? Then one header serves everything (fewer requests).
      if (prompt || now - sent_ms > 1000) {
        String u = rx; u.toUpperCase();
        if (hdr_step == 0) { hdr_step = 1; send("010C1"); break; }
        if (hdr_step == 1) {
          if (prompt && u.indexOf("410C") >= 0) { phys_hdr = true; olog("OBD: PCM answers on its own address, one header for all reads"); rx = ""; st = St::Idle; break; }
          olog("OBD: PCM wants the broadcast header for mode 01 (" + u + ")");
          hdr_step = 2; send("ATSH616AF1"); break;
        }
        rx = ""; st = St::Idle;
      }
      break;
    case St::Idle:
      if (dtc_req && dmr_step < 0) { start_dtc(); break; }
      // Streaming needs the fast serial link (about 3,000 characters a second).
      if (settings.obd_stream && fast_baud && !settings.obd_safe && !slow_now && !rapid_off && live.obd_ok_ms && mode == Mode::Poll && dmr_step < 0) { start_rapid(); break; }
      request_next(); break;
    case St::RapidSetup:
      if (prompt || now - sent_ms > 500) {
        rx.toUpperCase(); dbg(rx);
        // Each define must be confirmed: general response 7F 2C ... 00. A reply ending in 12 = refused.
        if (rapid_cmds[rapid_step].startsWith("2C") && rx.indexOf("7F2C") < 0) { rapid_failed("define not confirmed"); break; }
        if (rapid_cmds[rapid_step].startsWith("2A") && rx.indexOf("7F2A") >= 0) { rapid_failed("packet request refused"); break; }
        if (++rapid_step >= n_rapid) {
          send("ATMA"); rx = ""; st = St::Stream; mode = Mode::Stream; stream_start_ms = last_pkt_ms = now;
          olog("OBD: PCM streaming requested, listening");
          break;
        }
        send(rapid_cmds[rapid_step]);
      }
      break;
    case St::Stopping:
      if (prompt || now - st_ms > 500) {
        if (last_pkt_ms == stream_start_ms) { rapid_failed("no packets"); break; }
        if (dtc_req) { mode = Mode::Stream; rx = ""; start_dtc(); break; }   // stream still on in the PCM: stop it first
        mode = Mode::Poll; rx = ""; st = St::Idle;   // Idle sets the stream up again
      }
      break;
    case St::Waiting:
      // A reply that comes in after its timeout used to be taken as the answer to the NEXT request, which put
      // every reply one request late from then on. Only accept a prompt whose reply matches what was asked.
      if (prompt && now - sent_ms < 1000) {
        String u = rx; u.toUpperCase();
        static const uint16_t DMR_ADDR[] = {0, 0x1014, 0x0482, 0x0952, 0x13FC, 0x01A4, 0x1088, 0};
        char key[8] = "";
        if (dmr_step >= 0) { if (DMR_ADDR[dmr_step]) snprintf(key, sizeof key, "63%04X", DMR_ADDR[dmr_step]); else strcpy(key, "OK"); }
        else if (pending_pid) snprintf(key, sizeof key, "41%02X", pending_pid);
        bool refused = u.indexOf("NODATA") >= 0 || u.indexOf('?') >= 0 || u.indexOf(dmr_step >= 0 ? "7F23" : "7F01") >= 0 || u.indexOf("ERROR") >= 0;
        if (key[0] && u.indexOf(key) < 0 && !refused) {   // stale reply: keep waiting for the real one
          static int mm_logs = 0;
          if (mm_logs < 20) { mm_logs++; String t = u; t.replace("\r", "|"); olog("OBD: reply mismatch for " + last_cmd + " (want " + key + "): " + t); }
          rx = rx.substring(rx.lastIndexOf('>') + 1); break;
        }
      }
      if (prompt || now - sent_ms > 1000) {
        rx.toUpperCase();
        dbg(rx);
        if (dmr_step >= 0) {
          if (prompt) dmr_reply(dmr_step, rx);
          if (++dmr_pos < dmr_len) dmr_step = dmr_seq[dmr_pos];
          else if (dmr_seq == SEQ_WB || dmr_seq == SEQ_WB_P) dmr_step = -1;
          else {
            dmr_step = -1; last_dmr = now;
            dmr_fail = dmr_got ? 0 : dmr_fail + 1;
            live.imrc_dmr_ok = dmr_got || (live.imrc_dmr_ok && dmr_fail < 5);
          }
        } else if (prompt && pending_pid) decode(pending_pid, rx);
        st = St::Idle;
        if (post_cmd.length()) {   // queued follow-ups, '|' between commands
          int bar = post_cmd.indexOf('|');
          send(bar < 0 ? post_cmd : post_cmd.substring(0, bar)); post_cmd = bar < 0 ? String("") : post_cmd.substring(bar + 1);
          pending_pid = 0; dmr_step = -1; st = St::Waiting;
        }
      }
      break;
    case St::Stream: break;
    case St::Dtc:
      if (prompt || now - sent_ms > (dtc_step == n_dtc - 1 ? 3000u : 400u)) {
        rx.toUpperCase();
        if (dtc_step == n_dtc - 1) {
          if (dtc_req == 1) {
            if (!prompt) ble_evt("err:the PCM didn't answer the code request");
            else { String c = parse_dtcs(rx); ble_evt("dtc:" + (c.length() ? c : String("none"))); Serial.println("OBD codes: " + (c.length() ? c : String("none"))); }
          } else ble_evt(rx.indexOf("44") >= 0 ? String("msg:Codes cleared. The check engine light goes out; readiness monitors start over.") : String("err:the PCM didn't confirm the clear"));
          dtc_req = 0; st = St::Idle;     // Idle sets streaming up again if it was on
          if (phys_hdr) { send("ATSHC410F1"); pending_pid = 0; dmr_step = -1; st = St::Waiting; }
        } else send(dtc_cmds[++dtc_step]);
      }
      break;
  }
  if (st != St::Init && st != St::Reset && !live.obd_ok_ms && init_done_ms && (int32_t)(now - init_done_ms) > 15000) {
    olog("OBD: no answer from the PCM for 15 s, setting the adapter up again");
    // Fast link never got an answer: after two tries, use the slow plain link until the next power-up.
    if (fast_baud && ++fast_misses >= 2 && !slow_now) { slow_now = true; olog("OBD: fast link got nothing twice, using the slow link this drive"); }
    st = St::Reset; dmr_step = -1; if (dbg_left < 12) dbg_left = 12;
  }
  // Signed: a reading taken later in this same pass makes obd_ok_ms a few ms newer than 'now', which unsigned
  // math turned into ~49 days and forced a re-init every ~13 s.
  if (st != St::Init && live.obd_ok_ms && (int32_t)(now - live.obd_ok_ms) > 10000 && init_done_ms && (int32_t)(now - init_done_ms) > 10000) {
    olog("OBD: no good reading for 10 s (last " + String((int32_t)(now - live.obd_ok_ms) / 1000) + " s ago), setting the adapter up again");
    if (dbg_left < 12) dbg_left = 12;
    live.obd_ok_ms = 0; st = St::Reset; dmr_step = -1;
  }
}

// From the phone: read codes, or clear them (engine must be off, key on).
String obd_dtc(bool clear) {
  if (!live.obd_ok_ms) return "err:PCM not talking (key on?)";
  if (clear && !isnan(live.rpm) && live.rpm > 100) return "err:Turn the engine off (key on) to clear codes";
  dtc_req = clear ? 2 : 1;
  return clear ? "msg:Clearing codes..." : "msg:Reading codes...";
}
