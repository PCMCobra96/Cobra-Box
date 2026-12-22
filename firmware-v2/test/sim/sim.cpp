// Host simulation of the box's OBD code (obd.cpp, unchanged) against a model of the STN1110/ELM327 adapter
// and a J1850 PWM PCM. Virtual clock. Checks what the box sends, what it decodes and how it recovers.
#include "box.h"
#include <vector>
#include <map>
#include <cstdarg>

// ---------------------------------------------------------------- clock
static uint64_t now_us = 0;
uint32_t millis() { now_us += 5; return (uint32_t)(now_us / 1000); }   // every look at the clock costs 5 us
void delay(uint32_t ms) { now_us += (uint64_t)ms * 1000; }
static void advance(uint32_t ms) { now_us += (uint64_t)ms * 1000; }

// ---------------------------------------------------------------- console
ConsoleSerial Serial;
static std::string console_line; static bool quiet = false; static std::vector<std::string> console_log;
size_t ConsoleSerial::write(uint8_t c) {
  if (c == '\n') { console_log.push_back(console_line); if (!quiet) printf("    [box] %s\n", console_line.c_str()); console_line.clear(); }
  else if (c != '\r') console_line += (char)c;
  return 1;
}
int Print::printf(const char* f, ...) { char b[512]; va_list a; va_start(a, f); int n = vsnprintf(b, sizeof b, f, a); va_end(a); print(String(b)); return n; }

// ---------------------------------------------------------------- stubs for the rest of the box
Live live; Settings settings;
std::vector<std::string> phone;   // EVT lines sent to the phone
void ble_evt(const String& s) { phone.push_back(s.s); }
void ble_pump() {}
void test_say(const String& s) { Serial.println(s); }
void wb_from_pcm(float v, int) { live.afr = (settings.wb_slope * v + settings.wb_offset) * STOICH_AFR; }

// ---------------------------------------------------------------- adapter + PCM model
struct Byte { uint64_t t; uint32_t baud; char c; };
struct Adapter {
  bool powered = true;
  uint32_t baud = 9600, def_baud = 9600;   // def_baud: the rate it comes back to after ATZ / power-up
  bool obdlink = false;                    // answers like the OBDLink EX (STN2232, real battery volts)
  bool echo = true, spaces = true, headers = false;
  std::string hdr = "616AF1", line, last;
  int proto = 0;
  bool stbr = false; uint64_t stbr_deadline = 0; uint32_t stbr_old = 0;
  bool busy = false; uint64_t busy_until = 0;
  enum Bus { OK, BUSERR, NODATA, CABLE_OUT, FBERR } bus = OK;
  int slow_next = 0;           // answer the next N OBD requests late (1.2 s)
  int restart_after = -1;      // power dip: restart after N more OBD requests
  std::vector<std::string> heard;   // every command the adapter received, in order
  std::deque<Byte> out;
  uint64_t out_t = 0;
} A;
uint32_t box_baud = 9600;

void out(const std::string& s, uint32_t delay_ms, uint32_t baud = 0) {
  if (!baud) baud = A.baud;
  uint64_t t = std::max(now_us + (uint64_t)delay_ms * 1000, A.out_t);
  for (char c : s) { t += 10000000ull / baud; A.out.push_back({t, baud, c}); }
  A.out_t = t;
}
std::string sp(const std::string& hex) {    // "410C0BB8" -> "41 0C 0B B8" when spaces are on
  if (!A.spaces) return hex;
  std::string r; for (size_t i = 0; i < hex.size(); i += 2) { if (i) r += ' '; r += hex.substr(i, 2); } return r;
}
void reset_defaults() { A.echo = true; A.spaces = true; A.headers = false; A.hdr = "616AF1"; A.proto = 0; A.baud = A.def_baud; }

std::map<std::string, std::string> ram;   // PCM memory the scenarios can change
std::string pcm_answer(const std::string& req, uint32_t& ms) {
  // req = hex without spaces, possibly with a trailing response-count digit
  std::string r = req;
  if (A.bus == Adapter::BUSERR) { ms = 30; return "BUS ERROR"; }
  if (A.bus == Adapter::FBERR) { ms = 30; return "FB ERROR"; }
  if (A.bus == Adapter::NODATA || A.bus == Adapter::CABLE_OUT) { ms = 200; return "NO DATA"; }
  ms = 40;
  std::string mode = r.substr(0, 2);
  auto H = [&](const std::string& d) { return A.headers ? sp("416B10" + d + "5A") : sp(d); };
  if (mode == "01") {
    std::string pid = r.substr(2, 2);
    static std::map<std::string, std::string> v = {{"00", "BE3EB811"}, {"0C", "0BB8"}, {"0D", "50"}, {"05", "7B"}, {"11", "33"},
      {"10", "01F4"}, {"04", "40"}, {"0E", "90"}, {"0F", "50"}, {"03", "0200"}, {"06", "82"}, {"07", "7E"}, {"08", "80"}, {"09", "80"}, {"14", "5A"}, {"18", "64"}};
    if (!v.count(pid)) { ms = 200; return "NO DATA"; }
    return H("41" + pid + v[pid]);
  }
  if (mode == "23") {
    if (A.hdr != "C410F1") { ms = 200; return "NO DATA"; }
    std::string addr = r.substr(4, 4);
    auto& m = ram; if (m.empty()) m = {{"1014", "0000140100000000"}, {"0482", "00200000"}, {"0952", "00000000"},
      {"13FC", "02000000"}, {"01A4", "00800000"}, {"1088", "CA000000"}};
    std::string d = m.count(addr) ? m[addr].substr(0, 8) : "00000000";
    return A.headers ? sp("6CF010" + std::string("63") + addr + d + "11") : sp("63" + addr + d);
  }
  if (mode == "03") { ms = 300; return sp("43013300000000"); }
  if (mode == "04") { ms = 100; return sp("44"); }
  ms = 200; return "NO DATA";
}

void process(std::string cmd) {
  if (cmd.empty()) { cmd = A.last; if (cmd.empty()) { out("\r>", 1); return; } }   // bare CR repeats the last command
  A.heard.push_back(cmd);
  A.last = cmd;
  if (A.echo) out(cmd + "\r", 0);
  auto ok = [&]() { out("OK\r\r>", 2); };
  if (cmd == "ATZ" || cmd == "ATWS") {
    reset_defaults();   // back to its default rate, echo on
    out("\r\rELM327 v1.4b\r\r>", 900, A.def_baud);
    A.last.clear();
    return;
  }
  if (cmd == "ATI") { out("ELM327 v1.4b\r\r>", 2); return; }
  if (cmd == "STI") { out(A.obdlink ? "STN2232 v5.12.4\r\r>" : "STN1110 v4.0.1\r\r>", 2); return; }
  if (cmd == "STDI") { out(A.obdlink ? "OBDLink EX r2.7.1\r\r>" : "OBD-II to UART Interpreter\r\r>", 2); return; }
  if (cmd == "ATRV") { out(A.obdlink ? "14.0V\r\r>" : "0.5V\r\r>", 2); return; }
  if (cmd == "ATE0") { A.echo = false; ok(); return; }
  if (cmd == "ATE1") { A.echo = true; ok(); return; }
  if (cmd == "ATS0") { A.spaces = false; ok(); return; }
  if (cmd == "ATH0") { A.headers = false; ok(); return; }
  if (cmd == "ATH1") { A.headers = true; ok(); return; }
  if (cmd == "ATL0" || cmd == "ATAT2") { ok(); return; }
  if (cmd.rfind("ATSP", 0) == 0) { A.proto = cmd[4] - '0'; ok(); return; }
  if (cmd.rfind("ATSH", 0) == 0) { A.hdr = cmd.substr(4); ok(); return; }
  if (cmd == "STBR115200") {
    out("OK\r", 1);
    A.stbr = true; A.stbr_old = A.baud; A.stbr_deadline = A.out_t + 75000 + 20000;
    // switch, then the ID at the new rate
    uint64_t t = A.out_t + 2000;
    A.baud = 115200; A.out_t = t;
    out("ELM327 v1.4b\r", 0, 115200);
    A.stbr_deadline = A.out_t + 75000;
    return;
  }
  if (cmd.rfind("AT", 0) == 0 || cmd.rfind("ST", 0) == 0) { out("?\r\r>", 2); return; }
  // OBD request
  if (A.restart_after >= 0 && A.restart_after-- == 0) {   // power dip: the adapter restarts, banner at 9600
    reset_defaults(); A.out_t = 0; out("\r\rLV RESET\r\rELM327 v1.4b\r\r>", 50, A.def_baud); A.last.clear(); return;
  }
  uint32_t ms; std::string a = pcm_answer(cmd, ms);
  if (A.slow_next > 0) { A.slow_next--; ms = 1200; }
  out(a + "\r\r>", ms);
}

void adapter_rx(char c) {
  if (!A.powered) return;
  if (A.stbr) {
    if (now_us <= A.stbr_deadline && c == '\r') { A.stbr = false; out("OK\r\r>", 1); return; }
    if (now_us > A.stbr_deadline) { A.stbr = false; A.baud = A.stbr_old; }
  }
  if (c == '\r') { std::string l = A.line; A.line.clear(); process(l); return; }
  if (c == ' ' || c == '\n') return;
  A.line += (char)toupper((unsigned char)c);
}

// The USB jack: when sim_usb is on, the adapter model sits behind the box's USB host (OBDLink EX) and Serial1 has
// nothing on it (the SparkFun board is out of the picture).
bool sim_usb = false; uint32_t usb_baud = 115200; int usb_baud_changes = 0;
bool usb_obd_ready() { return sim_usb; }
int usb_obd_read(uint8_t* b, int max) {
  if (!sim_usb) return 0;
  if (A.stbr && now_us > A.stbr_deadline) { A.stbr = false; A.baud = A.stbr_old; }
  int n = 0;
  while (n < max && !A.out.empty() && A.out.front().t <= now_us) {
    Byte x = A.out.front(); A.out.pop_front();
    b[n++] = x.baud == usb_baud ? (uint8_t)x.c : (uint8_t)(0xF0 | (x.c & 0x0F));
  }
  return n;
}
int usb_obd_write(const uint8_t* b, int n) {
  if (!sim_usb) return 0;
  for (int i = 0; i < n; i++) {
    if (A.stbr && now_us > A.stbr_deadline) { A.stbr = false; A.baud = A.stbr_old; }
    if (A.powered && usb_baud == A.baud) adapter_rx((char)b[i]);
  }
  return n;
}
bool usb_obd_tx_idle() { return true; }
bool usb_obd_baud(uint32_t b) { usb_baud = b; usb_baud_changes++; advance(3); return true; }   // a control transfer takes a few ms
String usb_obd_name() { return String("OBDLink EX"); }

HardwareSerial Serial1;
size_t HardwareSerial::write(uint8_t c) {
  if (sim_usb) return 1;
  if (A.stbr && now_us > A.stbr_deadline) { A.stbr = false; A.baud = A.stbr_old; }
  if (A.powered && box_baud == A.baud) adapter_rx((char)c);
  else if (A.powered && c == '\r' && false) {}
  return 1;
}
void HardwareSerial::begin(uint32_t b, int, int, int) { box_baud = b; }
void HardwareSerial::updateBaudRate(uint32_t b) { box_baud = b; }
int HardwareSerial::available() {
  if (sim_usb) return 0;
  if (A.stbr && now_us > A.stbr_deadline) { A.stbr = false; A.baud = A.stbr_old; }
  int n = 0; for (auto& b : A.out) { if (b.t <= now_us) n++; else break; } return n;
}
int HardwareSerial::read() {
  if (sim_usb) return -1;
  if (A.out.empty() || A.out.front().t > now_us) return -1;
  Byte b = A.out.front(); A.out.pop_front();
  if (b.baud != box_baud) return 0xF0 | (b.c & 0x0F);   // wrong rate: garbage
  return (uint8_t)b.c;
}

// ---------------------------------------------------------------- scenarios
int fails = 0;
void check(bool ok, const char* what) { printf("  %s %s\n", ok ? "PASS" : "FAIL", what); if (!ok) fails++; }
void run_for(uint32_t ms) { uint64_t end = now_us + (uint64_t)ms * 1000; while (now_us < end) { obd_loop(); advance(1); } }
int count_heard(const std::string& c) { int n = 0; for (auto& h : A.heard) if (h == c) n++; return n; }
int count_console(const char* s) { int n = 0; for (auto& l : console_log) if (l.find(s) != std::string::npos) n++; return n; }
bool phone_has(const char* s) { for (auto& p : phone) if (p.find(s) != std::string::npos) return true; return false; }
void fresh() { A = Adapter(); box_baud = 9600; sim_usb = false; usb_baud = 115200; usb_baud_changes = 0; phone.clear(); console_log.clear(); live = Live(); }

int main(int argc, char** argv) {
  quiet = argc < 2;
  printf("1. Healthy car: power-up, find, setup, 115200, polling for 10 s\n");
  fresh(); obd_begin(); run_for(10000);
  {
    std::vector<std::string> first(A.heard.begin(), A.heard.begin() + std::min<size_t>(12, A.heard.size()));
    std::string seq; for (auto& h : first) seq += h + " ";
    printf("  adapter heard first: %s\n", seq.c_str());
    check(A.heard.size() > 10 && A.heard[0] == "ATI" && A.heard[1] == "ATZ", "starts with ATI, then ATZ");
    const char* setup[] = {"ATE0", "ATL0", "ATS0", "ATH0", "ATAT2", "ATSP1", "ATSH616AF1", "STI", "STBR115200"};
    bool inorder = true; size_t k = 0;
    for (auto& h : A.heard) if (k < 9 && h == setup[k]) k++;
    inorder = k == 9;
    check(inorder, "setup list sent in order, then STBR 115200");
    check(box_baud == 115200 && A.baud == 115200, "box and adapter both at 115200");
    check(fabsf(live.rpm - 750) < 0.1f, "RPM decoded 750 (0x0BB8 / 4)");
    check(fabsf(live.mph - 80 * 0.621371f) < 0.1f, "speed decoded 49.7 mph (80 km/h)");
    check(fabsf(live.ect_f - ((0x7B - 40) * 1.8f + 32)) < 0.1f, "coolant decoded 189 F");
    check(fabsf(live.tp_pct - 0x33 * 100.0f / 255) < 0.1f, "throttle decoded 20%");
    check(live.imrc_cmd == 1 && live.fan_lo == 1, "0x1016 flags decoded (IMRC open bit 4, fan low bit 2)");
    check(fabsf(live.wb_pcm_v - 0x8000 / 12800.0f) < 0.001f, "wideband 0x01A4 decoded 2.56 V");
    check(fabsf(live.pcm_vbat - 0xCA / 16.0f) < 0.01f, "PCM battery 0x1088 decoded 12.6 V");
    check(live.knock_all == 2, "knock counter 0x13FC decoded");
    check(live.obd_hz > 10, "PCM readings per second > 10");
    printf("  readings/s %u, RPM requests %d, wideband reads %d, adapter sent ATSH C410F1 %d times, back to 616AF1 %d times\n",
           (unsigned)live.obd_hz, count_heard("010C1"), count_heard("230001A41"), count_heard("ATSHC410F1"), count_heard("ATSH616AF1"));
    // header balance: every switch to the PCM header is followed by a switch back before the next mode 01 request
    bool bal = true; bool phys = false;
    for (auto& h : A.heard) { if (h == "ATSHC410F1") phys = true; else if (h == "ATSH616AF1") phys = false; else if (h.rfind("01", 0) == 0 && phys) bal = false; }
    check(bal, "no mode 01 request ever goes out on the PCM's physical header");
    bool readonly = true; for (auto& h : A.heard) { if (h.rfind("AT", 0) == 0 || h.rfind("ST", 0) == 0) continue; std::string m = h.substr(0, 2); if (m != "01" && m != "23") readonly = false; }
    check(readonly, "only mode 01 and 23 requests were sent (read-only)");
  }

  printf("2. Box restarts while the adapter stays on at 115200 (last command 010C1)\n");
  {
    A.heard.clear(); A.out.clear(); A.out_t = 0; console_log.clear();
    // fresh box state, adapter keeps running at 115200
    Adapter keep = A; fresh(); A = keep; A.heard.clear();
    obd_begin(); run_for(8000);
    check(A.baud == 115200 && box_baud == 115200, "found it again and back at 115200");
    check(live.obd_hz > 10, "PCM readings flowing again");
    check(count_heard("ATZ") == 1, "one ATZ");
  }

  printf("3. BUS ERROR on every request (what the box sees since Dec 18)\n");
  fresh(); obd_begin(); A.bus = Adapter::BUSERR; run_for(60000);
  {
    int reqs = 0; for (auto& h : A.heard) if (h.rfind("01", 0) == 0) reqs++;
    printf("  OBD requests in 60 s: %d, ATI checks %d, ATZ %d, phone lines %d\n", reqs, count_heard("ATI"), count_heard("ATZ"), (int)phone.size());
    check(reqs < 140, "slows down to about 1-2 requests a second");
    check(count_heard("ATZ") == 1, "no reset loop (adapter answers ATI, so it is never reset again)");
    check(phone.size() <= 6, "phone gets a few rate-limited lines, not a flood");
    check(phone_has("BUS ERROR"), "phone line names BUS ERROR");
    for (auto& p : phone) printf("    phone: %s\n", p.c_str());
  }

  printf("4. Key off (NO DATA) for 20 s, then key on\n");
  fresh(); obd_begin(); A.bus = Adapter::NODATA; run_for(20000);
  check(live.obd_hz == 0 && !live.obd_ok_ms, "no readings while key off");
  check(phone_has("NO DATA"), "phone told: adapter OK, PCM not answering");
  A.bus = Adapter::OK; run_for(5000);
  check(live.obd_hz > 10, "readings flow within 5 s of key on");
  check(count_heard("ATZ") == 1, "no reset in between");

  printf("5. OBD board unpowered (bench, laptop power only) for 60 s\n");
  fresh(); A.powered = false; obd_begin(); run_for(60000);
  printf("  find attempts (console lines): %d, phone lines: %d\n", count_console("OBD find: 9600"), (int)phone.size());
  check(phone_has("no OBD adapter found"), "phone told the adapter isn't answering");
  check(phone.size() <= 2, "not repeated every attempt");
  A.powered = true; run_for(40000);
  check(live.obd_hz > 10, "found within 40 s once powered");

  printf("6. Adapter restarts by itself mid-drive (power dip, LV RESET)\n");
  fresh(); obd_begin(); run_for(5000); A.restart_after = 20; run_for(15000);
  for (auto& p : phone) printf("    phone: %s\n", p.c_str());
  check(phone_has("restarted by itself") || phone_has("stopped answering ATI"), "restart noticed and reported");
  check(live.obd_hz > 10 && A.baud == 115200, "set up again and reading");

  printf("6b. The same restart landing on every kind of request (RPM, wideband, 3 s memory batch)\n");
  for (int at = 0; at < 40; at++) {
    fresh(); obd_begin(); run_for(5000); A.restart_after = at; run_for(25000);
    if (!(live.obd_hz > 10 && A.baud == 115200)) { printf("    stuck when it lands %d requests in\n", at); check(false, "reading again within 25 s"); }
  }
  check(true, "restart sweep finished");

  printf("7. One PCM answer comes 1.2 s late (after the box's 1 s timeout)\n");
  fresh(); obd_begin(); run_for(5000); { int before = count_console("TIMEOUT"); (void)before; }
  A.slow_next = 1; run_for(4000);
  {
    // After the late answer, every decoded value must still be right (no answers shifted by one).
    check(fabsf(live.rpm - 750) < 0.1f && fabsf(live.mph - 49.7f) < 0.1f && fabsf(live.tp_pct - 20) < 0.1f, "values still right after the late answer");
    check(live.obd_hz > 10, "still reading");
  }
  obd_dump(6);

  printf("8. Self-test 'board' (cable out of the car): healthy board -> NO DATA\n");
  fresh(); obd_begin(); run_for(4000); A.bus = Adapter::CABLE_OUT; console_log.clear();
  bool ok = obd_test("board");
  check(ok && count_console("PASS PWM: NO DATA") == 1, "board test passes");
  printf("9. Self-test 'board' with a faulty board (FB ERROR with nothing connected)\n");
  A.bus = Adapter::FBERR; console_log.clear();
  ok = obd_test("board");
  check(!ok && count_console("FAIL PWM: FB ERROR with NOTHING connected") == 1, "board test fails and blames the board");
  printf("10. Self-test 'car' (cable in, engine running)\n");
  A.bus = Adapter::OK; console_log.clear();
  ok = obd_test("car");
  check(ok, "car test passes");
  check(count_console("RPM = 750") == 1 && count_console("battery volts at the PCM = 12.62") == 1, "car test prints decoded RPM and battery");
  run_for(6000);
  check(live.obd_hz > 10 && A.baud == 115200 && !A.headers, "back to normal polling after the test (headers off, 115200)");

  printf("11. Codes: read from the phone\n");
  phone.clear(); String r = obd_dtc(false); run_for(3000);
  check(r.startsWith("msg:Reading"), "read accepted");
  check(phone_has("dtc:P0133"), "code P0133 decoded from 43 01 33");
  printf("12. Raw command filter\n");
  check(obd_raw("04").startsWith("refused"), "04 (clear codes) refused by raw");
  check(obd_raw("3B0101").startsWith("refused"), "3B (write) refused");
  check(obd_raw("2A0401").startsWith("refused"), "2A refused");
  check(obd_raw("STSBR 9600").startsWith("refused"), "STSBR (saved baud) refused");
  String rr = obd_raw("010C1");
  check(rr.startsWith("OK") || rr.indexOf("410C") >= 0, "010C1 allowed and answered");
  printf("    raw 010C1 -> %s\n", rr.c_str());
  run_for(3000);
  check(live.obd_hz > 10, "polling resumes after raw");

  printf("13. OBDLink EX on the USB jack (STN2232, factory rate 115200), power-up, engine running, 10 s\n");
  fresh(); sim_usb = true; A.obdlink = true; A.def_baud = A.baud = 115200; obd_begin(); run_for(10000);
  {
    std::string seq; for (size_t i = 0; i < std::min<size_t>(12, A.heard.size()); i++) seq += A.heard[i] + " ";
    printf("  adapter heard first: %s\n", seq.c_str());
    check(A.heard.size() > 10 && A.heard[0] == "ATI" && A.heard[1] == "ATZ", "found at 115200 on the first try, then ATZ");
    check(count_heard("STBR115200") == 0, "no baud switch needed (already 115200)");
    check(usb_baud == 115200 && A.baud == 115200, "USB link and adapter both at 115200");
    check(fabsf(live.rpm - 750) < 0.1f && fabsf(live.mph - 49.7f) < 0.1f, "RPM and speed decoded through USB");
    check(fabsf(live.wb_pcm_v - 0x8000 / 12800.0f) < 0.001f, "wideband (mode 23 with the PCM header) through USB");
    check(live.obd_hz > 10, "PCM readings per second > 10");
    check(phone_has("plugged in (OBDLink EX)") && phone_has("USB adapter"), "phone told the box reads the PCM through the USB adapter");
    printf("  readings/s %u\n", (unsigned)live.obd_hz);
    for (auto& p : phone) printf("    phone: %s\n", p.c_str());
    bool readonly = true; for (auto& h : A.heard) { if (h.rfind("AT", 0) == 0 || h.rfind("ST", 0) == 0) continue; std::string m = h.substr(0, 2); if (m != "01" && m != "23") readonly = false; }
    check(readonly, "only mode 01 and 23 requests were sent (read-only)");
    console_log.clear();
    bool ok2 = obd_test("car");
    check(ok2 && count_console("PASS adapter (USB adapter)") == 1 && count_console("14.0V") >= 1, "car test passes through USB, battery volts shown");
    console_log.clear();
    ok2 = obd_test("board");
    check(count_console("doesn't apply") == 1, "board test on the USB adapter explains and runs the car test");
    run_for(5000);
    check(live.obd_hz > 10, "polling again after the tests");
  }

  printf("14. OBDLink EX set to 38400 at the factory\n");
  fresh(); sim_usb = true; A.obdlink = true; A.def_baud = A.baud = 38400; obd_begin(); run_for(12000);
  check(count_heard("STBR115200") == 1 && usb_baud == 115200 && A.baud == 115200, "found at 38400, then switched to 115200");
  check(live.obd_hz > 10, "PCM readings per second > 10");

  printf("15. Running on the OBD board, then the USB adapter is plugged in, then unplugged again\n");
  fresh(); obd_begin(); run_for(6000);
  check(live.obd_hz > 10 && !sim_usb, "reading through the OBD board first");
  sim_usb = true; usb_baud = 9600; run_for(12000);
  check(live.obd_hz > 10, "switched to the USB link and reading");
  check(phone_has("plugged in (OBDLink EX)"), "phone told about the switch");
  sim_usb = false; run_for(15000);
  check(live.obd_hz > 10 && box_baud == 115200, "back on the OBD board and reading");
  check(phone_has("dropped off the jack"), "phone told about the switch back");

  printf("16. USB adapter plugged in but the car is off (adapter unpowered)\n");
  fresh(); sim_usb = true; A.obdlink = true; A.def_baud = A.baud = 115200; A.powered = false; obd_begin(); run_for(30000);
  check(phone_has("isn't answering") && phone.size() <= 3, "one clear line about the adapter needing the car's power");
  A.powered = true; run_for(40000);
  check(live.obd_hz > 10, "found once the key is on");

  printf("17. The box itself is held up 700 ms at a time (Dec 22: SD card stopped answering), adapter fine\n");
  fresh(); sim_usb = true; A.obdlink = true; A.def_baud = A.baud = 115200; obd_begin(); run_for(60000);
  check(live.obd_hz > 10 && !phone_has("readings are slow"), "no slow line while all is well");
  for (int i = 0; i < 90; i++) { obd_loop(); advance(700); }
  check(live.obd_hz <= 2, "readings fall to about 1 a second");
  check(phone_has("readings are slow") && phone_has("0 timeouts") && phone_has("the box is asking too slowly"), "phone told it is the box, not the adapter");

  printf("18. Misfire counters and the IMRC fault timer\n");
  fresh(); ram["1684"] = "03000000"; ram["1500"] = "05190000"; ram["1514"] = "7C000100"; obd_begin(); run_for(25000);
  {
    auto sum = [] { uint32_t t = 0; for (uint32_t v : live.mis_total) t += v; return t; };
    uint32_t t0 = sum(), c0 = live.mis_checked, k7 = live.mis_total[6], k5 = live.mis_total[4];
    check(t0 == 0 && live.mis_cyl == 0, "counts left over from the last drive are not counted as new");
    check(fabsf(live.imrc_timer_s - 0.375f) < 0.001f, "IMRC fault timer decoded 0.4 s");
    ram["1500"] = "64000000"; ram["1514"] = "00000000"; run_for(11000);          // the PCM starts a new block
    check(sum() == t0 && live.mis_checked == c0 + 100, "a new block at zero adds no misfires, 100 firings checked");
    ram["1514"] = "7C000000"; ram["1510"] = "07000000"; run_for(11000);          // Dec 6 log: injector 7 unplugged
    check(live.mis_total[6] == k7 + 124 && live.mis_total[4] == k5 + 7 && sum() == t0 + 131, "124 land on cylinder 7 and 7 on cylinder 5");
    check(live.mis_cyl == 7, "steady misfire reported on cylinder 7");
    run_for(30000);
    check(live.mis_total[6] == k7 + 124, "a count that stays put is counted once");
    run_for(130000);
    check(live.mis_cyl == 0, "the warning clears about two minutes after the last one");
    int n = count_heard("230015081"); live.wot = true; run_for(30000);
    check(count_heard("230015081") == n, "not read at full throttle");
    live.wot = false; ram["1508"] = "FFFFFFFF"; run_for(11000);
    check(live.mis_total[0] == 0 && live.mis_total[1] == 0, "a value too big for a counter is ignored");
    bool bal = true, phys = false;
    for (auto& h : A.heard) { if (h == "ATSHC410F1") phys = true; else if (h == "ATSH616AF1") phys = false; else if (h.rfind("01", 0) == 0 && phys) bal = false; }
    check(bal, "normal header always put back after the misfire reads");
    printf("  readings/s %u\n", (unsigned)live.obd_hz);
  }

  printf("\n%s: %d check(s) failed\n", fails ? "SOME FAILED" : "ALL PASSED", fails);
  return fails ? 1 : 0;
}
