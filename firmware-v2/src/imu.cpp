// G meter: SparkFun Qwiic 6DoF LSM6DSO on the same I2C bus as the ADC (plugs into the ADC
// board's second Qwiic port). Also accepts the Adafruit LSM6DSOX / LSM6DS3TR-C boards, which
// use the same registers.
//
// The box can sit at any angle under the dash. Two things set it up, both saved in flash:
//  1. "Zero" (phone button, or automatic the first time the car sits still): the box records
//     which way is down.
//  2. Forward is learned by itself: whenever the PCM speed says the car is clearly speeding up
//     or slowing down, the level part of the reading points forward (or back). After a few
//     launches and stops it knows forward and sideways, with no measuring.
//
// Output: live.g_long (+ = speeding up, - = braking) and live.g_lat (+ = turning right), in g.
#include "box.h"
#include <Wire.h>
#include <Preferences.h>

namespace {
uint8_t addr = 0;
uint32_t last_ms = 0, still_since = 0;
float raw[3] = {0, 0, 0};          // filtered specific force, sensor axes, g
float up[3] = {0, 0, 0};           // unit vector, "up" in sensor axes (what the sensor reads at rest)
float fwd[3] = {0, 0, 0};          // unit vector, car forward in sensor axes
float fsum[3] = {0, 0, 0};         // forward learning accumulator
int fcount = 0;
bool have_up = false, have_fwd = false, saved_fwd = false;
float cand[3] = {0, 0, 0}; bool have_cand = false;   // a forward that disagrees with the saved one, waiting for a 2nd vote
float prev_mph = NAN; uint32_t prev_obd = 0; float dvdt = 0;   // mph per second from the PCM
bool armed_prev = false;
// Re-level at every stop: while the car sits still, "down" is taken again from the sensor, so the meter
// reads 0 g when stopped even if the box shifted in its mount. Forward is kept, squared up to the new down.
float still_ref[3] = {0, 0, 0}; uint32_t still2_since = 0, last_relevel = 0; bool relevel_saved = true;

constexpr uint8_t WHO_AM_I = 0x0F, CTRL1_XL = 0x10, CTRL3_C = 0x12, OUTX_L_A = 0x28;
constexpr float LSB_G = 0.000122f;   // +/-4 g range

void wr(uint8_t r, uint8_t v) { Wire.beginTransmission(addr); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool rd(uint8_t r, uint8_t* b, int n) {
  Wire.beginTransmission(addr); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
float dot(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
bool norm(float* v) { float m = sqrtf(dot(v, v)); if (m < 1e-6f) return false; for (int i = 0; i < 3; i++) v[i] /= m; return true; }

void save() {
  Preferences p; p.begin("imu", false);
  p.putBytes("up", up, sizeof up); p.putBool("hu", have_up);
  p.putBytes("fwd", fwd, sizeof fwd); p.putBool("hf", have_fwd);
  p.end();
}
void load() {
  Preferences p; p.begin("imu", true);
  have_up = p.getBool("hu", false); have_fwd = p.getBool("hf", false);
  if (have_up) p.getBytes("up", up, sizeof up);
  if (have_fwd) p.getBytes("fwd", fwd, sizeof fwd);
  p.end();
  saved_fwd = have_fwd;
}

void set_up_now() {
  for (int i = 0; i < 3; i++) up[i] = raw[i];
  have_up = norm(up);
  have_fwd = false; have_cand = false; fcount = 0; fsum[0] = fsum[1] = fsum[2] = 0; saved_fwd = false;   // new angle: relearn forward
  save();
}

// Level part of the reading (gravity removed), sensor axes.
void level(float* h) { float k = dot(raw, up); for (int i = 0; i < 3; i++) h[i] = raw[i] - k * up[i]; }
// ---- Speed blend ----
// The G sensor's forward g, integrated 100 times a second, carries the speed between PCM readings.
// Each PCM reading (whole km/h, about 0.1 s old when it arrives) nudges the blend back toward it and
// trims the sensor's slow drift (bias, road grade). If PCM speed jumps ahead of what the car's actual
// acceleration allows, that's wheelspin: the PCM is trusted much less until it agrees again.
constexpr float G_TO_MPHS = 21.937f;     // 1 g = 21.94 mph per second
constexpr int HIST = 32;                 // 0.32 s of blended speed, 10 ms steps
float vhist[HIST]; int vh = 0;
float vf = NAN, bias = 0;
uint32_t last_fuse = 0, last_pcm = 0; float last_pcm_mph = NAN;

// PCM speed counts only while it is coming in (a stale 0 mph during a PCM dropout must not mean "stopped").
bool spd_fresh(uint32_t now) { return live.mph_ms && !isnan(live.mph) && (int32_t)(now - live.mph_ms) < 700; }

void fuse_speed(uint32_t now) {
  if (!have_fwd || isnan(live.g_long)) { live.fused_mph = NAN; return; }
  float dt = last_fuse ? (now - last_fuse) / 1000.0f : 0.01f;
  last_fuse = now;
  if (dt > 0.2f) { vf = NAN; }                      // loop stalled: start again from the next PCM reading
  bool pcm_new = live.mph_ms && live.mph_ms != last_pcm && !isnan(live.mph);
  if (isnan(vf)) {
    if (!pcm_new) return;
    vf = live.mph; for (int i = 0; i < HIST; i++) vhist[i] = vf;
  }
  vf += (live.g_long - bias) * G_TO_MPHS * dt;
  if (vf < 0) vf = 0;
  vhist[vh] = vf; vh = (vh + 1) % HIST;

  if (pcm_new) {
    float pcm = live.mph;
    float then = vhist[(vh - 10 + HIST * 2) % HIST];   // blend as it was 0.1 s ago, when the PCM measured
    float err = pcm - then;
    // Wheelspin: PCM gaining faster than the car really is.
    float pcm_rate = (!isnan(last_pcm_mph) && live.mph_ms > last_pcm) ? (pcm - last_pcm_mph) / ((live.mph_ms - last_pcm) / 1000.0f) : 0;
    float real_rate = (live.g_long - bias) * G_TO_MPHS;
    live.spin_imu = err > 1.5f && pcm_rate > real_rate + 6.0f;
    float k = live.spin_imu ? 0.03f : 0.35f;
    vf += k * err;
    for (int i = 0; i < HIST; i++) vhist[i] += k * err;
    if (!live.spin_imu && pcm > 5) bias -= 0.002f * err;   // slow drift correction
    bias = constrain(bias, -0.15f, 0.15f);
    last_pcm = live.mph_ms; last_pcm_mph = pcm;
  }
  // Parked and still: speed is exactly zero, and whatever the sensor reads is bias (or a sloped driveway).
  if (spd_fresh(now) && live.mph < 0.5f && fabsf(live.g_long - bias) < 0.03f && fabsf(live.g_lat) < 0.03f) {
    vf = 0; bias += 0.01f * (live.g_long - bias);
  }
  live.fused_mph = vf; live.fused_ms = now;
}
}  // namespace

bool imu_ok() { return addr != 0; }
bool imu_ready() { return addr && have_up && have_fwd; }

void imu_begin() {
  // Wire is already started by analog_begin() on GPIO 8/9.
  for (uint8_t a : {0x6B, 0x6A}) {
    addr = a; uint8_t who = 0;
    if (rd(WHO_AM_I, &who, 1) && (who == 0x6C || who == 0x6A || who == 0x69)) break;
    addr = 0;
  }
  if (!addr) return;
  wr(CTRL3_C, 0x44);    // block data update, auto-increment
  wr(CTRL1_XL, 0x48);   // accel 104 Hz, +/-4 g
  load();
}

// Phone's Zero button: car parked on level ground, engine running or not.
String imu_zero() {
  if (!addr) return "no G sensor found";
  set_up_now();
  return "G meter zeroed. Forward learns itself on the next few launches and stops.";
}

// Self-test: one raw reading of the 3 axes in g (about 1.0 g total when sitting still).
bool imu_read_g(float g[3]) {
  if (!addr) return false;
  uint8_t b[6];
  if (!rd(OUTX_L_A, b, 6)) return false;
  for (int i = 0; i < 3; i++) g[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * LSB_G;
  return true;
}

void imu_loop() {
  if (!addr) {
    // v2: a G sensor plugged in after power-up (loose Qwiic cable pushed back in) is found within 5 s.
    static uint32_t retry = 0;
    if (millis() - retry > 5000) { retry = millis(); imu_begin(); if (addr) { Serial.println("G sensor found"); ble_evt("msg:G sensor found"); } }
    return;
  }
  uint32_t now = millis();
  if (now - last_ms < 10) return;               // 100 Hz
  last_ms = now;
  uint8_t b[6];
  if (!rd(OUTX_L_A, b, 6)) return;
  for (int i = 0; i < 3; i++) {
    float v = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * LSB_G;
    raw[i] += 0.12f * (v - raw[i]);             // ~2 Hz low-pass: takes out engine and road buzz
  }

  // PCM acceleration, for learning forward
  // Only real speed readings count (RPM readings used to count as "speed unchanged" and halve the rate).
  bool fresh = spd_fresh(now);
  if (live.mph_ms != prev_obd && !isnan(live.mph)) {
    if (!isnan(prev_mph) && live.mph_ms > prev_obd) {
      float dt = (live.mph_ms - prev_obd) / 1000.0f;
      if (dt > 0.05f && dt < 1.0f) dvdt += 0.5f * ((live.mph - prev_mph) / dt - dvdt);
      else dvdt = 0;
    }
    prev_mph = live.mph; prev_obd = live.mph_ms;
  }
  if (!fresh) { dvdt = 0; fcount = 0; fsum[0] = fsum[1] = fsum[2] = 0; }   // PCM gone: learn nothing
  bool stopped = fresh && live.mph < 0.5f;

  // First time ever: take "down" after the car has sat still for 3 s.
  if (!have_up) {
    if (stopped) { if (!still_since) still_since = now; if (now - still_since > 3000) set_up_now(); }
    else still_since = 0;
    return;
  }

  // Stopped (PCM speed under 0.5 mph) and the reading steady within 0.02 g for 1.5 s: re-level.
  if (stopped) {
    float d = fabsf(raw[0] - still_ref[0]) + fabsf(raw[1] - still_ref[1]) + fabsf(raw[2] - still_ref[2]);
    if (!still2_since || d > 0.02f) { memcpy(still_ref, raw, sizeof still_ref); still2_since = now; }
    else if (now - still2_since > 1500 && now - last_relevel >= 100) {
      last_relevel = now;
      float u[3] = {raw[0], raw[1], raw[2]};
      if (norm(u)) {
        for (int i = 0; i < 3; i++) up[i] += 0.1f * (u[i] - up[i]);   // ~1 s to settle
        norm(up);
        if (have_fwd) { float k = dot(fwd, up); for (int i = 0; i < 3; i++) fwd[i] -= k * up[i]; norm(fwd); }
        relevel_saved = false;
      }
    }
  } else {
    still2_since = 0;
    if (!relevel_saved) { save(); relevel_saved = true; }   // keep the latest level for the next key-on
  }

  float h[3]; level(h);
  // Learn forward from clear speed changes (over 3 mph/s = 0.14 g) in a straight line: the level
  // reading has to match the PCM's rate (0.5x-2x, so no wheelspin or bumps) and, once forward is
  // known, have almost no sideways part (no corners).
  float hm = sqrtf(dot(h, h)), want = fabsf(dvdt) / G_TO_MPHS;
  bool straight = true;
  if (have_fwd) { float a = fabsf(dot(h, fwd)); straight = sqrtf(fmaxf(hm * hm - a * a, 0)) < 0.35f * a; }
  if (fresh && fabsf(dvdt) > 3.0f && live.mph > 3 && hm > 0.5f * want && hm < 2.0f * want && straight) {
    float s = dvdt > 0 ? 1.0f : -1.0f;
    for (int i = 0; i < 3; i++) fsum[i] += s * h[i];
    if (++fcount >= 150) {                      // about 1.5 s of hard speed change
      float f[3] = {fsum[0], fsum[1], fsum[2]};
      float k = dot(f, up); for (int i = 0; i < 3; i++) f[i] -= k * up[i];
      if (norm(f)) {
        if (!have_fwd) { memcpy(fwd, f, sizeof fwd); have_fwd = true; }
        else if (dot(f, fwd) > 0.7f) { for (int i = 0; i < 3; i++) fwd[i] += 0.2f * (f[i] - fwd[i]); norm(fwd); have_cand = false; }
        else if (have_cand && dot(f, cand) > 0.9f) {     // two runs agree the saved forward is wrong: take the new one
          memcpy(fwd, f, sizeof fwd); have_cand = false; saved_fwd = false; Serial.println("G meter: forward re-learned");
        } else { memcpy(cand, f, sizeof cand); have_cand = true; }
        if (!saved_fwd) { save(); saved_fwd = true; }
      }
      fcount = 0; fsum[0] = fsum[1] = fsum[2] = 0;
    }
  }
  if (!have_fwd) { live.g_long = live.g_lat = NAN; return; }

  // right = forward x up
  float right[3] = {fwd[1] * up[2] - fwd[2] * up[1], fwd[2] * up[0] - fwd[0] * up[2], fwd[0] * up[1] - fwd[1] * up[0]};
  live.g_long = dot(h, fwd);
  live.g_lat = dot(h, right);

  fuse_speed(now);

  // Peaks this drive
  if (live.g_long > live.g_acc_max) live.g_acc_max = live.g_long;
  if (-live.g_long > live.g_brk_max) live.g_brk_max = -live.g_long;
  if (fabsf(live.g_lat) > live.g_lat_max) live.g_lat_max = fabsf(live.g_lat);

  // Launch: the exact moment the car starts moving (sharper than the PCM's 0.5 mph), and the peak pull.
  bool armed = live.run_state == 1;
  if (armed && live.g_long > 0.12f && !live.imu_start_ms) live.imu_start_ms = now;
  if (armed && live.g_long < 0.05f) live.imu_start_ms = 0;          // false start, creeping
  if (armed && !armed_prev) live.imu_start_ms = 0;
  armed_prev = armed;
  if (live.run_state == 2 && live.run_elapsed < 3 && live.g_long > live.ln_peak_g) live.ln_peak_g = live.g_long;
}
