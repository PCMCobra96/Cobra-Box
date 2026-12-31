// Drives the box's real calc.cpp + gear.cpp with RPM and speed readings, the way obd.cpp delivers them.
// No arguments: a made-up drive with a PCM whose speed reading is late and in whole km/h, like the real one.
// With files: recorded drives, one reading per line: "<ms> R|M <rpm|mph> <right gear, 0 none, -1 unsure> <tp%>".
#include "box.h"
#include <vector>

static uint32_t sim_ms = 1000;
uint32_t millis() { return sim_ms; }
void delay(uint32_t ms) { sim_ms += ms; }
ConsoleSerial Serial;
size_t ConsoleSerial::write(uint8_t) { return 1; }
int Print::printf(const char*, ...) { return 0; }
void log_pull() {}
void log_fill(uint32_t, float, float, float, float, float) {}
bool imu_ready() { return false; }

struct Shift { bool up; int from, to; float rpm, target; uint32_t at; };
static std::vector<Shift> shifts;
void log_shift(bool up) {
  if (up) shifts.push_back({true, live.shift_from, live.shift_to, live.shift_rpm, 0, sim_ms});
  else shifts.push_back({false, live.ds_from, live.ds_to, live.ds_rpm, live.ds_target, sim_ms});
}

struct Reading { uint32_t ms; char kind; float value; int gear; float tp; };
struct Score {
  double in_gear = 0, right = 0, none = 0, wrong = 0, minutes = 0, rolling = 0, rolling_gear = 0; int changes = 0, flashes = 0;
  void add(const Score& o) { in_gear += o.in_gear; right += o.right; none += o.none; wrong += o.wrong; minutes += o.minutes; rolling += o.rolling; rolling_gear += o.rolling_gear; changes += o.changes; flashes += o.flashes; }
  void print(const char* name) const {
    printf("%-34s right %5.1f%%  N %5.1f%%  wrong %4.1f%%   display changes %4.1f a minute, flashes under 0.35 s %3.1f\n", name,
           100 * right / in_gear, 100 * none / in_gear, 100 * wrong / in_gear, changes / minutes, flashes / minutes);
    if (rolling > 0) printf("%-34s out of gear and rolling for over 2 s: a gear still shown %.0f%% of %.0f s\n", "", 100 * rolling_gear / rolling, rolling);
  }
};

// Plays the readings into the box, main loop every 20 ms. every_ms > 0 keeps only one reading per that long (a slow box).
static Score play(const std::vector<Reading>& r, uint32_t every_ms = 0) {
  Score s; sim_ms += 10000; calc_loop();
  uint32_t base = sim_ms, next = 0; size_t i = 0; int turn = 0, shown = live.gear_shown; uint32_t shown_at = 0, not_free = 0;
  for (uint32_t t = 0; i < r.size(); t += 20) {
    sim_ms = base + t;
    int right_gear = r[i].gear;
    for (; i < r.size() && r[i].ms <= t; i++) {
      if (every_ms) { if (r[i].ms < next || r[i].kind != (turn ? 'M' : 'R')) continue; turn ^= 1; next = r[i].ms + every_ms; }
      live.obd_ok_ms = sim_ms; live.tp_pct = r[i].tp;
      if (r[i].kind == 'R') { live.rpm = r[i].value; live.rpm_ms = sim_ms; } else { live.mph = r[i].value; live.mph_ms = sim_ms; }
    }
    calc_loop();
    int g = live.gear_shown;
    if (right_gear > 0) { s.in_gear += 0.02; (g == right_gear ? s.right : g ? s.wrong : s.none) += 0.02; }
    // 0 = known to be out of gear. After 2 s of that the display should say N.
    if (right_gear != 0) not_free = t; else if (t - not_free > 2000 && live.mph > 4) { s.rolling += 0.02; if (g) s.rolling_gear += 0.02; }
    if (g != shown) { s.changes++; if (shown && t - shown_at < 350) s.flashes++; shown = g; shown_at = t; }
    s.minutes += 0.02 / 60;
  }
  return s;
}

static std::vector<Reading> load(const char* path) {
  std::vector<Reading> r; Reading x; FILE* f = fopen(path, "r"); if (!f) return r;
  while (fscanf(f, "%u %c %f %d %f", &x.ms, &x.kind, &x.value, &x.gear, &x.tp) == 5) r.push_back(x);
  fclose(f); return r;
}

// ---- the made-up drive ----
struct Leg { float secs; int gear; float accel, tp; };          // gear 0 = clutch in (or neutral)
struct Drive {
  std::vector<Reading> r; float v = 0, y = 0, rpm = 800; double t = 0; int n = 0; double next = 0;
  static float nv(int g) { return GEAR_RATIOS[g - 1] * AXLE_RATIO * 805.0f / 60; }
  void leg(const Leg& l, float rpm_to = 850) {
    for (float e = 0; e < l.secs; e += 0.005f, t += 0.005) {
      v = max(0.0f, v + l.accel * 0.005f); y += (v - y) * 0.005f / 0.72f;
      if (l.gear) rpm = max(v * nv(l.gear), rpm > v * nv(l.gear) && v < 8 ? 1600.0f : 0.0f);      // slips the clutch under 8 mph
      else rpm += (rpm_to - rpm) * 0.005f / 0.12f;
      if (t < next) continue;
      next = t + 0.055 + 0.03 * ((n * 7919) % 10) / 10 - 0.01;
      int right_gear = l.gear && e > 0.25f && (l.gear > 1 || v > 9) ? l.gear : l.gear || e < 2.0f || v < 0.1f ? -1 : 0;
      bool kind = n++ & 1;
      r.push_back({(uint32_t)(t * 1000), kind ? 'M' : 'R', kind ? floorf(y * 1.609344f) * 0.621371f : roundf(rpm * 4) / 4, right_gear, l.tp});
    }
  }
};

static int bad = 0;
static void check(bool ok, const char* what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) bad++; }

int main(int argc, char** argv) {
  if (argc > 1) {
    bool list = !strcmp(argv[1], "-shifts"); if (list) { argv++; argc--; }      // also print every shift: file, second, gears, RPM
    Score all, slow; int up = 0, down = 0;
    for (int i = 1; i < argc; i++) { auto r = load(argv[i]); if (r.empty()) { printf("can't read %s\n", argv[i]); return 1; } size_t n = shifts.size(); uint32_t t0 = sim_ms + 10000; all.add(play(r));
      if (list) for (; n < shifts.size(); n++) printf("%s %.2f %d %d %.0f\n", argv[i], (shifts[n].at - t0) / 1000.0, shifts[n].from, shifts[n].to, shifts[n].rpm); }
    for (auto& s : shifts) (s.up ? up : down)++;
    for (int i = 1; i < argc; i++) slow.add(play(load(argv[i]), 1000));
    all.print("full speed"); slow.print("1 reading a second");
    printf("%d upshifts and %d downshifts logged, tire size learned %.0f revs per mile\n", up, down, live.tire_revs_mile);
    return 0;
  }
  live.tire_revs_mile = 786;                                     // what the box had before v2.7
  Drive d;
  d.leg({2, 0, 0, 0});
  // Hard pull through the gears, 0.35 s clutch time
  d.leg({3.0f, 1, 9, 90}); d.leg({0.35f, 0, -1, 5}, 4200); d.leg({3.0f, 2, 8, 90}); d.leg({0.35f, 0, -1, 5}, 4300);
  d.leg({3.0f, 3, 6, 90}); d.leg({0.4f, 0, -1, 5}, 4400); d.leg({2.0f, 4, 4, 90});
  auto pull = d.r; Score p = play(pull); size_t n_pull = shifts.size();
  p.print("hard pull 1-2-3-4");
  check(p.right > 0.97 * p.in_gear && p.wrong < 0.02 * p.in_gear, "hard pull: right gear shown");
  check(n_pull == 3 && shifts[0].from == 1 && shifts[1].from == 2 && shifts[2].from == 3 && shifts[2].to == 4, "hard pull: three upshifts logged, right gears");
  bool rpm_ok = n_pull == 3; const float left[3] = {27 * Drive::nv(1), 50.6f * Drive::nv(2), 68.3f * Drive::nv(3)};
  for (int i = 0; rpm_ok && i < 3; i++) { printf("     shift %d-%d at %.0f rpm, really %.0f\n", shifts[i].from, shifts[i].to, shifts[i].rpm, left[i]); if (fabsf(shifts[i].rpm - left[i]) > 350) rpm_ok = false; }
  check(rpm_ok, "hard pull: shift RPM right to within one reading");

  // Slow to 45, blip down to 3rd, then clutch in and coast to a stop
  Drive e; e.v = e.y = 70; e.rpm = 70 * Drive::nv(5);
  e.leg({4, 5, 0, 15}); e.leg({5, 5, -5, 1}); e.leg({0.5f, 0, -3, 5}, 43.5f * Drive::nv(3)); e.leg({4, 3, -2, 5}); size_t before = shifts.size();
  e.leg({9, 0, -4, 0}); e.leg({3, 0, 0, 0});
  Score q = play(e.r);
  q.print("downshift, then coast to a stop");
  check(q.right > 0.97 * q.in_gear, "downshift: right gear shown");
  check(shifts.size() == before + 1 && !shifts.back().up && shifts.back().from == 5 && shifts.back().to == 3, "downshift 5-3 logged once, coasting logs none");
  if (shifts.size() > before) printf("     downshift 5-3: %.0f rpm one reading before 3rd took hold, 3rd needs %.0f\n", shifts.back().rpm, shifts.back().target);
  check(live.gear_shown == 0, "stopped: N shown");

  // Out of gear from 45 mph down to a stop, idling at 1,350 like the real car does while it rolls
  Drive c; c.v = c.y = 45; c.rpm = 45 * Drive::nv(4); c.leg({3, 4, 0, 15}); before = shifts.size();
  c.leg({12, 0, -4, 0}, 1350); size_t had = shifts.size();
  Score k = play(c.r); k.print("rolling to a stop out of gear");
  check(k.rolling > 4 && k.rolling_gear < 0.1 * k.rolling, "rolling out of gear: N stays up");
  check(shifts.size() == had, "rolling out of gear: no downshifts logged");
  // The same idle speed, but really in 2nd: braking, then holding 13 mph
  Drive o; o.v = o.y = 28; o.rpm = 28 * Drive::nv(2); o.leg({2, 2, 0, 15}); o.leg({3, 2, -5, 0}); o.leg({5, 2, 0, 8});
  Score u = play(o.r); u.print("slowing to 13 mph in 2nd");
  check(u.right > 0.95 * u.in_gear, "slow in 2nd: 2 stays up");

  // Tire size: 12 minutes of ordinary cruising
  Drive h; h.v = h.y = 60; h.rpm = 60 * Drive::nv(5);
  for (int i = 0; i < 40; i++) { h.leg({9, 5, i % 2 ? 0.8f : -0.8f, 15}); h.leg({9, 5, 0, 15}); }
  Score w = play(h.r); w.print("cruise in 5th");
  printf("     tire size learned: %.0f revs per mile (really 805)\n", live.tire_revs_mile);
  check(fabsf(live.tire_revs_mile - 805) < 6, "tire size learned from cruising");
  check(w.right > 0.99 * w.in_gear, "cruise: right gear shown");

  // Nonsense readings for a while (every value the PCM's bytes can hold, any spacing), then the pull again
  uint32_t seed = 1; auto rnd = [&seed](uint32_t n) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) % n; };
  for (int i = 0; i < 300000; i++) {
    sim_ms += rnd(20) ? rnd(200) : rnd(6000); live.obd_ok_ms = sim_ms; live.tp_pct = rnd(101);
    if (rnd(2)) { live.rpm = rnd(65536) / 4.0f; live.rpm_ms = sim_ms; } else { live.mph = rnd(256) * 0.621371f; live.mph_ms = sim_ms; }
    calc_loop();
    if (live.gear < 0 || live.gear > 5 || live.gear_shown < 0 || live.gear_shown > 5 || !(live.tire_revs_mile > 700 && live.tire_revs_mile < 900)) { check(false, "nonsense readings: values stay sane"); break; }
  }
  live.tire_revs_mile = 805;
  Score x = play(pull); x.print("hard pull after nonsense readings");
  check(x.right > 0.95 * x.in_gear, "nonsense readings: works again right after");

  Score s = play(pull, 350); s.print("same pull, 3 readings a second");
  live.obd_ok_ms = 0; sim_ms += 5000; calc_loop();
  check(live.gear_shown == 0 && live.gear == 0, "readings stopped: no gear shown");
  printf(bad ? "%d checks failed\n" : "all gear checks passed\n", bad);
  return bad ? 1 : 0;
}
