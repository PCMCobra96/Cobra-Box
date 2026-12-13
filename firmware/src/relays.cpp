// Body controls: parking lights, locks, trunk, windows.
// All relays are off at power-up. Windows only move while the phone keeps sending the command
// (hold to run), stop 0.4 s after the last one, never run longer than 6 s, and can never drive
// up and down at the same time. Only one window moves at a time, so one 20 A fuse covers both motors.
#include "box.h"
#include <Preferences.h>

namespace {
struct Pulse { int pin; uint32_t until; };
Pulse pulses[3] = {{PIN_RLY_LOCK, 0}, {PIN_RLY_UNLOCK, 0}, {PIN_RLY_TRUNK, 0}};

struct Window {
  int pin_up, pin_dn;
  int dir = 0;              // +1 up, -1 down, 0 stopped
  uint32_t started = 0, keepalive = 0, stopped_at = 0;
  Window(int u, int d) : pin_up(u), pin_dn(d) {}
};
Window win[2] = {{PIN_RLY_LUP, PIN_RLY_LDN}, {PIN_RLY_RUP, PIN_RLY_RDN}};
bool park_on = false;
// Window position for the phone's 3D car view: 0 = up, 1 = down, from how long the box ran each motor.
// Only knows box moves (the door switches bypass the box). Saved so it survives power-off.
constexpr float WIN_TRAVEL_MS = 3500;   // full up-to-down time (estimate)
float win_pos[2] = {0, 0};
uint32_t win_last[2] = {0, 0};
Preferences win_prefs;
void win_save() { win_prefs.putFloat("wl", win_pos[0]); win_prefs.putFloat("wr", win_pos[1]); }
void win_track(int i, uint32_t now) {
  if (win[i].dir) {
    win_pos[i] -= win[i].dir * (float)(now - win_last[i]) / WIN_TRAVEL_MS;
    if (win_pos[i] < 0) win_pos[i] = 0; if (win_pos[i] > 1) win_pos[i] = 1;
  }
  win_last[i] = now;
}

constexpr uint32_t WIN_KEEPALIVE_MS = 400, WIN_MAX_MS = 6000, WIN_REVERSE_GAP_MS = 300;
constexpr uint32_t PULSE_MS = 500, TRUNK_MS = 700;

void out(int pin, bool on) { digitalWrite(pin, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW); }

void win_stop(Window& w) {
  int i = (&w == &win[0]) ? 0 : 1;
  win_track(i, millis());
  out(w.pin_up, false); out(w.pin_dn, false);
  if (w.dir) win_save();
  if (w.dir) w.stopped_at = millis();
  w.dir = 0;
}

bool win_run(Window& w, int dir) {
  uint32_t now = millis();
  Window& other = (&w == &win[0]) ? win[1] : win[0];
  if (other.dir != 0) win_stop(other);                           // one motor at a time
  if (w.dir == dir) { w.keepalive = now; return true; }        // still holding
  if (w.dir != 0) { win_stop(w); return false; }                 // reversing: stop first
  if (now - w.stopped_at < WIN_REVERSE_GAP_MS) return false;
  out(dir > 0 ? w.pin_dn : w.pin_up, false);                     // other lead always off first
  out(dir > 0 ? w.pin_up : w.pin_dn, true);
  w.dir = dir; w.started = now; w.keepalive = now; win_last[(&w == &win[0]) ? 0 : 1] = now;
  return true;
}
}  // namespace

void relays_begin() {
  const int pins[] = {PIN_RLY_PARK, PIN_RLY_LOCK, PIN_RLY_UNLOCK, PIN_RLY_TRUNK,
                      PIN_RLY_LUP, PIN_RLY_LDN, PIN_RLY_RUP, PIN_RLY_RDN};
  for (int p : pins) { out(p, false); pinMode(p, OUTPUT); out(p, false); }
  win_prefs.begin("win", false);
  win_pos[0] = win_prefs.getFloat("wl", 0); win_pos[1] = win_prefs.getFloat("wr", 0);
}

// Commands from the phone:
//   park on | park off | lock | unlock | trunk
//   win L up | win L down | win R up | win R down | win L stop | win R stop | allstop
bool relays_command(const String& cmd) {
  uint32_t now = millis();
  if (cmd == "allstop") { win_stop(win[0]); win_stop(win[1]); return true; }
  if (cmd == "park on")  { park_on = true;  out(PIN_RLY_PARK, true);  return true; }
  if (cmd == "park off") { park_on = false; out(PIN_RLY_PARK, false); return true; }
  if (cmd == "lock" || cmd == "unlock") {
    Pulse& p = pulses[cmd == "lock" ? 0 : 1];
    Pulse& other = pulses[cmd == "lock" ? 1 : 0];
    out(other.pin, false); other.until = 0;
    out(p.pin, true); p.until = now + PULSE_MS;
    return true;
  }
  if (cmd == "trunk") {
    if (!isnan(live.mph) && live.mph > 3) return false;   // not while moving
    out(pulses[2].pin, true); pulses[2].until = now + TRUNK_MS; return true;
  }
  if (cmd.startsWith("win ") && cmd.length() >= 7) {
    Window& w = win[cmd.charAt(4) == 'R' ? 1 : 0];
    String a = cmd.substring(6);
    if (a == "up") return win_run(w, +1);
    if (a == "down") return win_run(w, -1);
    if (a == "stop") { win_stop(w); return true; }
  }
  return false;
}

void relays_loop() {
  uint32_t now = millis();
  for (auto& p : pulses) if (p.until && (int32_t)(now - p.until) >= 0) { out(p.pin, false); p.until = 0; }
  win_track(0, now); win_track(1, now);
  for (auto& w : win) {
    if (!w.dir) continue;
    if (now - w.keepalive > WIN_KEEPALIVE_MS || now - w.started > WIN_MAX_MS) win_stop(w);
  }
}

bool relays_park_on() { return park_on; }
int relays_win_pct(int i) { return (int)(win_pos[i & 1] * 100 + 0.5f); }
