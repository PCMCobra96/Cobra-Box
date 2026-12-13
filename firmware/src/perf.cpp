// Performance timers: 0-30, 0-60, 0-100, 30-70 roll, 1/8 and 1/4 mile ET and trap speed.
// Speed comes from the PCM over OBD-II. At full throttle the box reads speed about 3 to 4 times
// a second, so each crossing is interpolated between readings and distance is integrated from
// speed. Expect about +/-0.2 s on 0-60 and +/-0.3 s on the quarter mile: good for comparing
// your own runs, not a timeslip.
#include "box.h"

namespace {
float prev_mph = NAN; uint32_t prev_ms = 0;
uint32_t stopped_since = 0;
double t_start = 0;            // seconds (millis/1000) when the car started rolling
double feet = 0;
double roll_30 = -1;           // time the car passed 30 mph this pull, for 30-70
float armed_rpm = NAN;         // latest RPM while sitting at the line
bool hooked = false;           // drivetrain locked up in 1st (clutch fully out)
bool scored = false;

// Time between two readings at which speed crossed `target`.
double cross(double t0, float v0, double t1, float v1, float target) {
  if (v1 == v0) return t1;
  return t0 + (t1 - t0) * (target - v0) / (v1 - v0);
}

void reset_run() {
  live.t_0_30 = live.t_0_60 = live.t_0_100 = live.t_eighth = live.mph_eighth = NAN;
  live.t_quarter = live.mph_quarter = live.t_30_70 = NAN;
  live.run_elapsed = 0; live.run_feet = 0; feet = 0; live.t_60ft = NAN;
  live.ln_rpm = live.ln_slip = live.ln_min_rpm = live.ln_score = NAN; live.ln_spin = 0; live.ln_tip = 0;
  live.ln_peak_g = NAN;
  hooked = false; scored = false;
}

// Launch score, 0-100. Mostly the 60-foot time (2.0 s or quicker on street tires = 100), with
// deductions for bogging, wheelspin, and a long clutch slip. The tip tells you what to change.
void score_launch() {
  if (scored || isnan(live.t_60ft)) return;
  scored = true;
  float s = 100.0f - max(0.0f, live.t_60ft - 2.0f) * 60.0f;
  bool bog = !isnan(live.ln_min_rpm) && live.ln_min_rpm < 1700;
  bool spin = live.ln_spin > 0.25f;
  bool slow_clutch = !isnan(live.ln_slip) && live.ln_slip > 1.3f;
  if (bog) s -= 15;
  s -= min(30.0f, live.ln_spin * 25.0f);
  if (slow_clutch) s -= 10;
  live.ln_score = roundf(constrain(s, 0.0f, 100.0f));
  live.ln_tip = spin ? 2 : bog ? 1 : slow_clutch ? 3 : (live.ln_score < 75 ? 4 : 0);
}
}  // namespace

void perf_begin() {}

// The phone's 0-60 button: clear the last result and wait for a stop.
void perf_arm() {
  reset_run();
  live.run_state = (!isnan(live.mph) && live.mph < 0.5f) ? 1 : 0;
  stopped_since = 0; live.quick_run = true;
}

void perf_loop() {
  // Speed source: GPS (20 readings a second) whenever it has a good fix, else the PCM (3-4 a second).
  // The source is held for the whole of a run so one run never mixes the two.
  // Priority: GPS board (if fitted, with a good fix) > G sensor + PCM blend (100 Hz) > PCM alone.
  // 0 = PCM, 1 = blend, 2 = GPS.
  static int src = 0;
  bool blend_ok = !isnan(live.fused_mph) && millis() - live.fused_ms < 100;
  int want = gps_good() ? 2 : blend_ok ? 1 : 0;
  if (live.run_state != 2 && want != src) { src = want; prev_mph = NAN; prev_ms = 0; }
  if (live.run_state == 2 && want < src) {          // source dropped out mid-run: fall back
    bool lost = (src == 2 && millis() - live.gps_ms > 1000) || (src == 1 && !blend_ok);
    if (lost) { src = want; prev_mph = NAN; prev_ms = 0; }
  }
  bool src_gps = src == 2;
  uint32_t now; float v;
  if (src == 2) { now = live.gps_ms; v = live.gps_mph; }
  else if (src == 1) { now = live.fused_ms; v = live.fused_mph; }
  else { if (isnan(live.mph) || !live.obd_ok_ms) return; now = live.obd_ok_ms; v = live.mph; }
  if (now == prev_ms) return;               // no new reading yet
  double t1 = now / 1000.0, t0 = prev_ms / 1000.0;

  if (!isnan(prev_mph)) {
    // Roll-on 30-70 works from any pull, not just from a stop.
    if (prev_mph < 30 && v >= 30 && live.tp_pct > 80) roll_30 = cross(t0, prev_mph, t1, v, 30);
    if (roll_30 > 0 && prev_mph < 70 && v >= 70) { live.t_30_70 = cross(t0, prev_mph, t1, v, 70) - roll_30; roll_30 = -1; }
    if (live.tp_pct < 50) roll_30 = -1;

    switch (live.run_state) {
      case 0:  // wait until stopped for 1 s
      case 3:
        if (v < 0.5f) { if (!stopped_since) stopped_since = now; if (now - stopped_since > 1000) { live.run_state = 1; } }
        else stopped_since = 0;
        break;
      case 1:  // armed: start the clock when the car moves
        if (v < 0.5f) armed_rpm = live.rpm;
        if (v >= 0.5f) {
          bool q = live.quick_run;
          reset_run(); live.quick_run = q;
          live.ln_rpm = armed_rpm;
          t_start = cross(t0, prev_mph, t1, v, 0.5f) - 0.15;   // rollout allowance for the first half mph
          // With the G sensor, use the moment the car actually lurched forward instead (more exact).
          if (live.imu_start_ms && t1 * 1000.0 - live.imu_start_ms < 2000) t_start = live.imu_start_ms / 1000.0;
          live.imu_start_ms = 0;
          feet = 0; live.run_state = 2; live.run_gps = src_gps; live.run_src = src;
        }
        break;
      case 2: {
        double dt = t1 - t0;
        double seg_feet = (prev_mph + v) / 2.0 * 5280.0 / 3600.0 * dt;
        double feet_before = feet; feet += seg_feet;
        auto mark = [&](float target, float& out) {
          if (isnan(out) && prev_mph < target && v >= target) out = cross(t0, prev_mph, t1, v, target) - t_start;
        };
        mark(30, live.t_0_30); mark(60, live.t_0_60); mark(100, live.t_0_100);
        // Launch: clutch slip ends when RPM/MPH matches 1st gear. After that, RPM running ahead of
        // 1st gear at speed means the tires are spinning; RPM sagging under 1700 means it bogged.
        double el = t1 - t_start;
        if (el < 4 && v < 40) {
          // With the clutch switch: slip ends the moment the pedal is fully up (exact). Without it:
          // when engine and wheel speed lock together in 1st.
          if (!hooked && live.clutch_ok) {
            if (!live.clutch_in && live.clutch_up_ms / 1000.0 > t_start) { hooked = true; live.ln_slip = live.clutch_up_ms / 1000.0 - t_start; }
          } else if (!hooked && live.gear == 1) { hooked = true; live.ln_slip = el; }
          if (hooked) {
            if (isnan(live.ln_min_rpm) || live.rpm < live.ln_min_rpm) live.ln_min_rpm = live.rpm;
            float nv1 = GEAR_RATIOS[0] * AXLE_RATIO * live.tire_revs_mile / 60.0f;
            // With the blend or GPS, v is true road speed, so RPM running ahead of 1st gear is spin even when the PCM's own speed agrees.
            bool true_speed = src > 0;
            if (((live.gear == 0 || true_speed) && v > 3 && live.rpm / v > nv1 * 1.10f && live.tp_pct > 50) || (src == 1 && live.spin_imu)) live.ln_spin += dt;
          }
        }
        auto dist = [&](double target_ft, float& t_out, float& mph_out) {
          if (isnan(t_out) && feet_before < target_ft && feet >= target_ft) {
            double frac = (target_ft - feet_before) / seg_feet;
            t_out = (t0 + frac * dt) - t_start;
            mph_out = prev_mph + frac * (v - prev_mph);
          }
        };
        { float m60 = 0; dist(60, live.t_60ft, m60); }
        score_launch();
        dist(660, live.t_eighth, live.mph_eighth);
        dist(1320, live.t_quarter, live.mph_quarter);
        live.run_elapsed = t1 - t_start; live.run_feet = feet;
        // Run ends at the quarter mile, when the driver lifts, or after 30 s.
        bool lifted = live.tp_pct < 20 && live.run_elapsed > 2;
        if (!isnan(live.t_quarter) || lifted || live.run_elapsed > 30 || v < 0.5f) {
          live.run_state = 3; stopped_since = 0;
          if (!isnan(live.t_0_30)) log_run();
          live.quick_run = false;
        }
        break;
      }
    }
  }
  prev_mph = v; prev_ms = now;
}

// Fan and A/C indicators. Inputs are debounced over 200 ms.
void inputs_loop() {
  static uint32_t last = 0; static int lo = 0, hi = 0, ac = 0;
  static bool init = false;
  if (!init) { pinMode(PIN_IN_FAN_LO, INPUT); pinMode(PIN_IN_FAN_HI, INPUT); pinMode(PIN_IN_AC, INPUT); init = true; }
  if (millis() - last < 20) return;
  last = millis();
  auto step = [](int& c, bool on) { c = constrain(c + (on ? 1 : -1), 0, 10); };
  step(lo, digitalRead(PIN_IN_FAN_LO) == LOW);   // PCM grounds the relay coil to turn the fan on
  step(hi, digitalRead(PIN_IN_FAN_HI) == LOW);
  step(ac, digitalRead(PIN_IN_AC) == HIGH);      // clutch feed has 12 V when engaged
  if (live.pcm_flags_ms && millis() - live.pcm_flags_ms < 3000) return;   // the PCM's own fan / A/C bits win (no wire taps needed)
  // No fan / A/C wire taps are installed (the PCM's bits replace them), so an unwired pin floats low and
  // looked like "fan high". Only trust the wires if settings say they're fitted; otherwise show off.
  if (!settings.io_taps) { live.fan_lo = live.fan_hi = live.ac = false; return; }
  live.fan_lo = lo > 5; live.fan_hi = hi > 5; live.ac = ac > 5;
}
