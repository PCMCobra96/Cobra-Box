// Derived values: fuel flow, MPG, tank level, gear and RPM at each shift.
#include "box.h"
#include <Preferences.h>
#include <Wire.h>

Live live;
Settings settings;

namespace {
Preferences prefs;
uint32_t last_ms = 0, last_save_ms = 0;
// Shift tracking
int held_gear = 0;           // last gear seen for a solid 0.3 s
int cand_gear = 0; uint32_t cand_since = 0;
float peak_rpm_in_gear = 0, peak_mph_in_gear = 0; uint32_t left_gear_ms = 0;
// Recent RPM history so the shift RPM is the reading just before the clutch went in
float rpm_hist[8] = {0}; float mph_hist[8] = {0}; int hist_i = 0;
// Downshift rev-match: the last OBD reading taken before the new gear showed up is the engine
// speed the driver had (after the blip) when the clutch came out.
uint32_t last_obd_seen = 0;
float prev_rpm_sample = NAN, prev_mph_sample = NAN;   // previous OBD reading
float pre_rpm = NAN, pre_mph = NAN;                   // reading just before the new gear appeared
float ds_sum = 0;
bool pull_open = false;      // a full-throttle pull is in progress (through its upshifts)
float rpm_rate = 0;          // RPM per second while in gear (to estimate the true shift RPM between OBD readings)
uint32_t prev_rate_ms = 0; float prev_rate_rpm = NAN;

// Full-throttle torque curve learned from the G sensor: forward g divided by the gear ratio,
// in 250 RPM steps from 2000 to 7000. Compares gears at the same road speed to find the best
// upshift point for this car, tune and tires.
constexpr int TQ_BINS = 21;
float tq[TQ_BINS] = {0};
uint16_t tq_n[TQ_BINS] = {0};

float tq_at(float rpm, bool* ok) {
  float x = (rpm - 2000.0f) / 250.0f;
  int i = (int)floorf(x);
  if (i < 0 || i >= TQ_BINS - 1 || tq_n[i] < 6 || tq_n[i + 1] < 6) { *ok = false; return 0; }
  float f = x - i;
  return tq[i] + f * (tq[i + 1] - tq[i]);
}

// Alert debounce: a condition has to hold this long before the alert shows, so one bad reading
// doesn't set off the alarm.
struct Hold { uint32_t since; };
Hold holds[16];
bool held(int bit_index, bool cond, uint32_t ms, uint32_t now) {
  if (!cond) { holds[bit_index].since = 0; return false; }
  if (!holds[bit_index].since) holds[bit_index].since = now;
  return now - holds[bit_index].since >= ms;
}
int bit_index(uint16_t b) { int i = 0; while (b > 1) { b >>= 1; i++; } return i; }

// Gear for best fuel economy: the highest gear that keeps the engine above a lugging floor.
// The floor rises with throttle, because pulling hard at very low RPM lugs the engine.
// No advice when accelerating hard, coasting (fuel is cut anyway) or crawling.
int eco_advice(float rpm, float mph, float tp, int gear) {
  if (gear == 0 || isnan(rpm) || isnan(mph) || isnan(tp) || mph < 15 || tp > 35 || tp < 2) return 0;
  float floor_rpm = 1300.0f + max(0.0f, tp - 12.0f) * 20.0f;      // 1300 cruising, ~1750 at 35% throttle
  int best = 1;
  for (int g = 5; g >= 1; g--) {
    float r = mph * GEAR_RATIOS[g - 1] * AXLE_RATIO * live.tire_revs_mile / 60.0f;
    // Upshift advice needs 100 RPM of room so it doesn't flicker right at the floor.
    if (r >= floor_rpm + (g > gear ? 100.0f : 0.0f)) { best = g; break; }
  }
  if (best > gear) return best;                    // shift up
  if (best < gear && rpm < floor_rpm - 150.0f) return best;   // lugging: shift down
  return gear;                                     // already right
}

float nv_expected(int g) {  // RPM per MPH in gear g (1..5)
  return GEAR_RATIOS[g - 1] * AXLE_RATIO * live.tire_revs_mile / 60.0f;
}

int match_gear(float rpm, float mph, float* err_out) {
  if (isnan(rpm) || isnan(mph) || mph < 4 || rpm < 700) return 0;
  float nv = rpm / mph, best_err = 1e9; int best = 0;
  for (int g = 1; g <= 5; g++) {
    float e = fabsf(nv / nv_expected(g) - 1.0f);
    if (e < best_err) { best_err = e; best = g; }
  }
  if (err_out) *err_out = best_err;
  return best_err < 0.07f ? best : 0;   // >7% off = clutch slipping or in
}

float fuel_level_from_sender(float v) {
  if (isnan(v) || isnan(settings.fuel_v_empty) || isnan(settings.fuel_v_full)) return NAN;
  float f = (v - settings.fuel_v_empty) / (settings.fuel_v_full - settings.fuel_v_empty);
  return constrain(f, 0.0f, 1.0f) * TANK_GALLONS;   // linear until a multi-point table is measured
}
}  // namespace

void settings_load() {
  prefs.begin("box", true);
  settings.fuel_v_empty = prefs.getFloat("fv_e", NAN);
  settings.fuel_v_full = prefs.getFloat("fv_f", NAN);
  settings.fp_v = prefs.getFloat("fp_v", NAN);
  settings.fp_f = prefs.getFloat("fp_f", NAN);
  settings.wb_slope = prefs.getFloat("wb_s", settings.wb_slope);
  settings.wb_offset = prefs.getFloat("wb_o", settings.wb_offset);
  settings.mpg_correction = prefs.getFloat("mpgc", 1.0f);
  settings.tank_gal_at_fill = prefs.getFloat("tank", TANK_GALLONS);
  settings.gal_used_since_fill = prefs.getFloat("used", 0);
  settings.tire_revs_mile = prefs.getFloat("tire", DEFAULT_TIRE_REVS_PER_MILE);
  settings.passkey = prefs.getUInt("pass", settings.passkey);
  settings.oil_div = prefs.getFloat("oildiv", 1.0f);
  settings.oil_v0 = prefs.getFloat("oilv0", 0.5f); settings.oil_k = prefs.getFloat("oilk", OIL_K_DEFAULT);
  settings.oil_cv = prefs.getFloat("oilcv", NAN); settings.oil_cp = prefs.getFloat("oilcp", NAN);
  // Dec 14: the Dec 13 car readings (gauge ~50 psi at 1.70-1.94 V on the box) fit a 0-150 psi sender, not 0-100.
  // Move the old 100 psi default over once, unless the scale was already matched to the gauge.
  bool oil_mig = prefs.getUChar("oilmig", 0) < 1;
  if (oil_mig && isnan(settings.oil_cv) && fabsf(settings.oil_k - 25.0f) < 0.01f) { settings.oil_k = OIL_K_DEFAULT; settings.oil_v0 = 0.5f; }
  settings.wb_tap = prefs.getBool("wbtap", false);
  settings.boost = prefs.getBool("boost", false); settings.boost_max = prefs.getFloat("boostmax", 0);
  settings.baro_psia = prefs.getFloat("baro", BARO_SEA_PSIA);
  settings.obd_safe = prefs.getBool("obdsafe", false);
  settings.obd_stream = prefs.getBool("obdstrm", false);
  settings.tune_slot = prefs.getInt("slot", 0);
  settings.miles_since_fill = prefs.getFloat("mfill", 0);
  settings.odo_mi = prefs.getDouble("odo", 0);
  live.trip_miles = prefs.getFloat("tripmi", 0);      // the trip keeps counting across drives until reset
  live.trip_gal = prefs.getFloat("tripgal", 0);
  settings.oil_at_mi = prefs.getDouble("oilat", 0);
  settings.oil_interval_mi = prefs.getFloat("oilint", 2000);
  settings.odo_set = prefs.getBool("odoset", false);
  settings.last_price = prefs.getFloat("price", NAN);
  settings.mpg_avg = prefs.getFloat("mpgavg", NAN);
  settings.fill_count = prefs.getInt("fills", 0);
  if (prefs.getBytesLength("tq") == sizeof(tq)) prefs.getBytes("tq", tq, sizeof(tq));
  if (prefs.getBytesLength("tqn") == sizeof(tq_n)) prefs.getBytes("tqn", tq_n, sizeof(tq_n));
  prefs.end();
  live.tire_revs_mile = settings.tire_revs_mile;
  // v1 wrote the one-time oil migration while the settings were open read-only (the write never stuck): do it here.
  if (oil_mig) { prefs.begin("box", false); prefs.putFloat("oilk", settings.oil_k); prefs.putFloat("oilv0", settings.oil_v0); prefs.putUChar("oilmig", 1); prefs.end(); }
}

void settings_save() {
  prefs.begin("box", false);
  prefs.putFloat("fv_e", settings.fuel_v_empty);
  prefs.putFloat("fv_f", settings.fuel_v_full);
  prefs.putFloat("fp_v", settings.fp_v);
  prefs.putFloat("fp_f", settings.fp_f);
  prefs.putFloat("wb_s", settings.wb_slope);
  prefs.putFloat("wb_o", settings.wb_offset);
  prefs.putFloat("mpgc", settings.mpg_correction);
  prefs.putFloat("tank", settings.tank_gal_at_fill);
  prefs.putFloat("used", settings.gal_used_since_fill);
  prefs.putFloat("tire", live.tire_revs_mile);
  prefs.putUInt("pass", settings.passkey);
  prefs.putFloat("oildiv", settings.oil_div);
  prefs.putFloat("oilv0", settings.oil_v0); prefs.putFloat("oilk", settings.oil_k);
  prefs.putFloat("oilcv", settings.oil_cv); prefs.putFloat("oilcp", settings.oil_cp);
  prefs.putBool("wbtap", settings.wb_tap);
  prefs.putBool("boost", settings.boost); prefs.putFloat("boostmax", settings.boost_max); prefs.putFloat("baro", settings.baro_psia);
  prefs.putBool("obdsafe", settings.obd_safe);
  prefs.putBool("obdstrm", settings.obd_stream);
  prefs.putInt("slot", settings.tune_slot);
  prefs.putFloat("mfill", settings.miles_since_fill);
  prefs.putDouble("odo", settings.odo_mi);
  prefs.putFloat("tripmi", live.trip_miles);
  prefs.putFloat("tripgal", live.trip_gal);
  prefs.putDouble("oilat", settings.oil_at_mi);
  prefs.putFloat("oilint", settings.oil_interval_mi);
  prefs.putBool("odoset", settings.odo_set);
  prefs.putFloat("price", settings.last_price);
  prefs.putFloat("mpgavg", settings.mpg_avg);
  prefs.putInt("fills", settings.fill_count);
  prefs.putBytes("tq", tq, sizeof(tq));
  prefs.putBytes("tqn", tq_n, sizeof(tq_n));
  prefs.end();
}

// Called from the phone after filling up (fill to full, then type the pump's gallons and price).
// Real MPG for the tank = miles since the last fill / gallons the pump put back in. The box
// compares that to the fuel it counted and nudges its MPG factor, so live MPG, tank level and
// range get more accurate every tank. Each fill-up goes in fills.csv for the history screen.
String calc_fill_up(float gallons_added, float price, uint32_t unix_time) {
  String msg;
  if (gallons_added < 1.0f || gallons_added > TANK_GALLONS + 1.0f) return "Gallons look wrong, not saved";
  float miles = settings.miles_since_fill;
  float mpg_pump = NAN, mpg_box = NAN;
  if (settings.gal_used_since_fill > 2.0f && miles > 20.0f) {
    mpg_pump = miles / gallons_added;
    mpg_box = miles / settings.gal_used_since_fill;
    float ratio = gallons_added / settings.gal_used_since_fill;   // >1 = box under-counted fuel
    settings.mpg_correction = constrain(settings.mpg_correction * (0.7f + 0.3f * ratio), 0.7f, 1.3f);
    settings.mpg_avg = isnan(settings.mpg_avg) ? mpg_pump : settings.mpg_avg + 0.3f * (mpg_pump - settings.mpg_avg);
    msg = "This tank " + String(mpg_pump, 1) + " mpg (box counted " + String(mpg_box, 1) + "). MPG factor now " + String(settings.mpg_correction, 3);
  } else {
    msg = "Fill-up saved. MPG starts counting from here";
  }
  if (price > 0.5f && price < 20.0f) settings.last_price = price;
  log_fill(unix_time, gallons_added, price, miles, mpg_pump, mpg_box);
  settings.fill_count++;
  settings.gal_used_since_fill = 0;
  settings.miles_since_fill = 0;
  settings.tank_gal_at_fill = TANK_GALLONS;
  settings_save();
  return msg;
}

// Best full-throttle upshift RPM out of `from_gear`: the RPM where the next gear, at the same road
// speed, would pull harder. Learned from the G sensor; until there's enough data (or with no G
// sensor) it's SHIFT_RPM_DEFAULT. Never above 300 RPM under the limiter.
float shift_target(int from_gear) {
  if (from_gear < 1 || from_gear > 4) return SHIFT_RPM_DEFAULT;
  float ratio = GEAR_RATIOS[from_gear] / GEAR_RATIOS[from_gear - 1];
  bool any = false;
  for (float r = 4500; r <= REV_LIMIT - 300; r += 50) {
    bool ok1 = true, ok2 = true;
    float now_g = tq_at(r, &ok1) * GEAR_RATIOS[from_gear - 1];
    float next_g = tq_at(r * ratio, &ok2) * GEAR_RATIOS[from_gear];
    if (!ok1 || !ok2) continue;
    any = true;
    if (next_g >= now_g) return r;
  }
  return any ? REV_LIMIT - 300 : SHIFT_RPM_DEFAULT;
}

// Alarm buzzer on GPIO41: fast double beep while a red warning is on. Harmless with nothing wired.
// Also drives a SparkFun Qwiic Buzzer (BOB-24474, I2C 0x34) if one is on the Qwiic chain: same pattern, no extra wiring.
namespace {
bool qbuzz = false; int qbuzz_state = -1;
void qbuzz_write(uint8_t reg, const uint8_t* d, int n) {
  Wire.beginTransmission(0x34); Wire.write(reg); for (int i = 0; i < n; i++) Wire.write(d[i]); Wire.endTransmission();
}
}
void buzzer_loop() {
  static bool init = false;
  if (!init) {
    pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW); init = true;
    // Qwiic Buzzer: ID register 0x00 reads 0x5E. Then tone 2730 Hz (its loudest), volume 4 (max), duration 0 (until turned off).
    Wire.beginTransmission(0x34); Wire.write((uint8_t)0x00);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x34, 1) == 1 && Wire.read() == 0x5E) {
      const uint8_t cfg[5] = {2730 >> 8, 2730 & 0xFF, 4, 0, 0};
      qbuzz_write(0x03, cfg, 5); qbuzz = true;
    }
  }
  bool red = live.alerts & AL_RED;
  uint32_t ph = millis() % 1000;
  bool on = red && (ph < 120 || (ph > 220 && ph < 340));
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  if (qbuzz && (int)on != qbuzz_state) { uint8_t v = on; qbuzz_write(0x08, &v, 1); qbuzz_state = on; }   // write only on change
}

void calc_begin() { last_ms = millis(); }

void calc_loop() {
  uint32_t now = millis();
  if (now - last_ms < 100) return;
  float dt_h = (now - last_ms) / 3.6e6f;
  last_ms = now;
  bool engine_data = (live.obd_ok_ms && now - live.obd_ok_ms < 2000);

  live.wot = !isnan(live.tp_pct) && live.tp_pct > 80;

  // ---- Fuel flow and MPG ----
  // Fuel = air / AFR. Uses the measured wideband AFR when it's valid (right at full throttle,
  // where the engine runs rich), otherwise stoichiometric.
  if (engine_data && !isnan(live.maf_gs)) {
    float afr = (!isnan(live.afr) && live.afr > 9 && live.afr < 19) ? live.afr : STOICH_AFR;
    float gph = live.maf_gs / afr * 3600.0f / GAS_GRAMS_PER_GALLON * settings.mpg_correction;
    // Decel fuel cutoff: closed throttle above idle RPM with a lean wideband means no fuel.
    if (!isnan(live.tp_pct) && live.tp_pct < 3 && live.rpm > 1500 && !isnan(live.afr) && live.afr > 18) gph = 0;
    live.fuel_gph = gph;
    float mph = isnan(live.mph) ? 0 : live.mph;
    live.mpg_inst = (gph > 0.05f && mph > 3) ? min(99.9f, mph / gph) : NAN;
    live.trip_miles += mph * dt_h;
    live.trip_gal += gph * dt_h;
    settings.gal_used_since_fill += gph * dt_h;
    settings.miles_since_fill += mph * dt_h;
    live.mpg_trip = live.trip_gal > 0.02f ? live.trip_miles / live.trip_gal : NAN;
  }

  // ---- Odometer (double: a float can't add tiny steps to a 6-digit number) ----
  if (engine_data && !isnan(live.mph) && live.mph > 0.5f) settings.odo_mi += (double)live.mph * dt_h;

  // ---- Tank level: sender blended with fuel burned ----
  float by_sender = fuel_level_from_sender(live.fuel_v);
  float by_burn = settings.tank_gal_at_fill - settings.gal_used_since_fill;
  if (!isnan(by_sender)) {
    // Trust fuel burned for the first few gallons after a fill, then lean on the sender more.
    float w = constrain(settings.gal_used_since_fill / 6.0f, 0.2f, 0.7f);
    live.fuel_gal = w * by_sender + (1 - w) * by_burn;
  } else {
    live.fuel_gal = by_burn;  // until the sender is calibrated
  }
  live.mpg_tank = (settings.gal_used_since_fill > 0.3f) ? settings.miles_since_fill / settings.gal_used_since_fill : NAN;
  {
    // Range: the long-run pump average once there is one, else this tank, else this drive.
    float m = !isnan(settings.mpg_avg) ? settings.mpg_avg : !isnan(live.mpg_tank) ? live.mpg_tank : live.mpg_trip;
    live.range_mi = (!isnan(m) && !isnan(live.fuel_gal)) ? live.fuel_gal * m : NAN;
  }
  live.trip_cost = isnan(settings.last_price) ? NAN : live.trip_gal * settings.last_price;
  bool fuel_known = settings.fill_count > 0 || !isnan(by_sender);

  // ---- Gear and shifts ----
  rpm_hist[hist_i] = isnan(live.rpm) ? 0 : live.rpm;
  mph_hist[hist_i] = isnan(live.mph) ? 0 : live.mph;
  hist_i = (hist_i + 1) % 8;

  float err;
  int g = engine_data ? match_gear(live.rpm, live.mph, &err) : 0;
  live.gear = g;
  {
    // Advice changes only after it has been steady for 1.5 s.
    static int eco_cand = 0; static uint32_t eco_since = 0;
    int e = engine_data ? eco_advice(live.rpm, live.mph, live.tp_pct, g) : 0;
    if (e != eco_cand) { eco_cand = e; eco_since = now; }
    if (now - eco_since > 1500 || e == 0) live.eco_gear = e;
  }

  // Learn the real tire size from steady 3rd/4th gear cruising.
  if (g == 3 || g == 4) {
    if (!isnan(live.tp_pct) && live.tp_pct > 5 && live.tp_pct < 40 && live.mph > 25) {
      float implied = (live.rpm / live.mph) * 60.0f / (GEAR_RATIOS[g - 1] * AXLE_RATIO);
      live.tire_revs_mile += 0.002f * (implied - live.tire_revs_mile);
    }
  }

  bool new_sample = live.obd_ok_ms != last_obd_seen;
  if (g != cand_gear) { cand_gear = g; cand_since = now; pre_rpm = prev_rpm_sample; pre_mph = prev_mph_sample; }
  bool stable = (now - cand_since) > 300;

  if (held_gear > 0 && g == held_gear) {
    // Still in gear: remember the most recent RPM/speed for when the clutch goes in.
    peak_rpm_in_gear = live.rpm; peak_mph_in_gear = live.mph; left_gear_ms = now;
    if (new_sample) {
      if (!isnan(prev_rate_rpm) && live.obd_ok_ms > prev_rate_ms) {
        float r = (live.rpm - prev_rate_rpm) * 1000.0f / (live.obd_ok_ms - prev_rate_ms);
        rpm_rate += 0.5f * (r - rpm_rate);
      }
      prev_rate_rpm = live.rpm; prev_rate_ms = live.obd_ok_ms;
    }
  } else {
    prev_rate_rpm = NAN;
  }
  if (stable && g > 0 && g != held_gear) {
    // Upshift = new gear is one or two higher and the clutch gap was under 2.5 s.
    if (held_gear > 0 && g > held_gear && now - left_gear_ms < 2500 && peak_rpm_in_gear > 2000) {
      live.shift_from = held_gear; live.shift_to = g;
      live.shift_rpm = peak_rpm_in_gear; live.shift_mph = peak_mph_in_gear;
      live.shift_ms = now; live.shift_count++;
      log_shift(true);
      // Part of a full-throttle pull? Add it to the short-shift report. The clutch went in some
      // time after the last OBD reading, so add half a reading's worth of RPM climb.
      if (pull_open && live.ps_n < 4) {
        int k = live.ps_n++;
        live.ps_from[k] = held_gear;
        live.ps_rpm[k] = min(REV_LIMIT, peak_rpm_in_gear + max(0.0f, rpm_rate) * 0.15f);
        live.ps_target[k] = shift_target(held_gear);
        if (live.ps_rpm[k] < live.ps_target[k] - SHORT_SHIFT_MARGIN) live.ps_short++;
      }
    }
    // Downshift = new gear lower, clutch gap under 3 s, car still rolling.
    // Score: 100 when the RPM just before engagement was right on what the lower gear needs,
    // dropping to 0 at 30% off. Positive error = over-revved, negative = under (the car lurches).
    // With the clutch switch, use the engine and road speed at the moment the pedal came up instead.
    if (live.clutch_ok && live.clutch_up_ms && now - live.clutch_up_ms < 1500 && !isnan(live.clutch_up_rpm) && !isnan(live.clutch_up_mph)) {
      pre_rpm = live.clutch_up_rpm; pre_mph = live.clutch_up_mph;
    }
    if (held_gear > 0 && g < held_gear && now - left_gear_ms < 3000 && !isnan(pre_mph) && pre_mph > 8 && !isnan(pre_rpm)) {
      float target = pre_mph * nv_expected(g);
      float err = (pre_rpm - target) / target;
      live.ds_from = held_gear; live.ds_to = g; live.ds_rpm = pre_rpm; live.ds_target = target;
      live.ds_score = roundf(constrain(100.0f * (1.0f - fabsf(err) / 0.30f), 0.0f, 100.0f));
      live.ds_count++; ds_sum += live.ds_score; live.ds_avg = ds_sum / live.ds_count;
      log_shift(false);
    }
    held_gear = g;
  }
  if (g == 0 && now - left_gear_ms > 3000) held_gear = 0;  // sat in neutral
  if (new_sample) { last_obd_seen = live.obd_ok_ms; prev_rpm_sample = live.rpm; prev_mph_sample = live.mph; }

  // ---- Safety alerts ----
  uint16_t a = 0;
  bool running = live.rpm > 600 && engine_data;
  static uint32_t run_since = 0;
  if (!running) run_since = 0; else if (!run_since) run_since = now;
  bool warm_run = running && now - run_since > 60000;
  auto set = [&](uint16_t bit, bool cond, uint32_t ms) { if (held(bit_index(bit), cond, ms, now)) a |= bit; };
  // Lean at full throttle: over 13.2 AFR above 3000 RPM. With knock retard off nothing else catches it.
  // Skip the first 0.5 s of each full-throttle stretch: the wideband reads lean for a moment at every
  // tip-in and after every shift (seen in the Dec 5 logs), which isn't a real lean condition.
  static uint32_t wot_since = 0;
  if (!live.wot) wot_since = 0; else if (!wot_since) wot_since = now;
  // In boost the limit is tighter (12.3 AFR over 2 psi) and doesn't need the throttle or RPM from the PCM.
  bool lean_wot = live.wot && now - wot_since > 500 && live.rpm > 3000 && live.afr > 13.2f;
  static uint32_t boost_since = 0;
  if (!(live.boost_psi > 2.0f)) boost_since = 0; else if (!boost_since) boost_since = now;
  bool lean_boost = boost_since && now - boost_since > 500 && live.afr > 12.3f;
  set(AL_LEAN_WOT, !isnan(live.afr) && (lean_wot || lean_boost), 400);
  set(AL_BOOST_HIGH, settings.boost_max > 0 && live.boost_psi > settings.boost_max, 200);
  // Oil: under 10 psi per 1000 RPM, never under 10 psi, once the engine is running.
  // Without RPM, 3 psi of vacuum or 2 psi of boost also proves it is running (then only the 10 psi floor applies).
  bool running_map = live.boost_psi < -3.0f || live.boost_psi > 2.0f;
  float oil_min = running ? max(10.0f, live.rpm / 100.0f) : 10.0f;
  set(AL_OIL_LOW, (running || running_map) && !isnan(live.oil_psi) && live.oil_psi < oil_min, 700);
  set(AL_ECT_HOT, !isnan(live.ect_f) && live.ect_f > 230, 2000);
  set(AL_ECT_WARM, !isnan(live.ect_f) && live.ect_f > 220 && live.ect_f <= 230, 5000);
  set(AL_VOLT, !isnan(live.vbat) && running && (live.vbat < 12.4f || live.vbat > 15.2f), 5000);
  // Part throttle lean: wideband over 15.8 with real load (decel fuel cut excluded by the throttle check).
  set(AL_LEAN_PART, !live.wot && !isnan(live.tp_pct) && live.tp_pct > 15 && live.rpm > 1200 && !isnan(live.afr) && live.afr > 15.8f, 2000);
  // Trims: short + long term over +25% on either bank means the PCM is adding all the fuel it can.
  // Works with the wideband dead. Only in closed loop (part throttle, warm).
  {
    float b1 = (isnan(live.stft1) || isnan(live.ltft1)) ? NAN : live.stft1 + live.ltft1;
    float b2 = (isnan(live.stft2) || isnan(live.ltft2)) ? NAN : live.stft2 + live.ltft2;
    bool lean = (!isnan(b1) && b1 > 25) || (!isnan(b2) && b2 > 25);
    set(AL_TRIM_LEAN, warm_run && !live.wot && lean, 3000);
  }
  set(AL_IAT_HOT, !isnan(live.iat_f) && live.iat_f > 150, 5000);
  set(AL_FUEL_LOW, fuel_known && running && ((!isnan(live.fuel_gal) && live.fuel_gal < 2.5f) || (!isnan(live.range_mi) && live.range_mi < 35)), 10000);
  set(AL_WB_DEAD, warm_run && !isnan(live.wb_v) && (live.wb_v > 4.9f || live.wb_v < 0.2f), 10000);
  // Fuel pressure drop at full throttle. A vacuum-referenced regulator raises pressure when the throttle opens,
  // so the reference is the highest pressure seen in the first second of the pull, not the pressure before it.
  {
    static uint32_t wot_since = 0;
    if (live.wot && running) {
      if (!wot_since) { wot_since = now; live.fp_wot_peak = NAN; }
      if (now - wot_since < 1000 && !isnan(live.fuel_psi) && (isnan(live.fp_wot_peak) || live.fuel_psi > live.fp_wot_peak)) live.fp_wot_peak = live.fuel_psi;
    } else wot_since = 0;
    bool drop = wot_since && now - wot_since > 1000 && !isnan(live.fp_wot_peak) && !isnan(live.fuel_psi) && live.fuel_psi < live.fp_wot_peak - 5.0f;
    set(AL_FP_DROP, drop, 300);
  }
  // IMRC: commanded open for 1.5 s but the position still reads closed (or the other way for 3 s).
  {
    static int last_cmd = -1; static uint32_t cmd_since = 0; static bool counted = false;
    bool fresh = live.imrc_ok_ms && now - live.imrc_ok_ms < 3000;
    if (fresh && live.imrc_cmd != last_cmd) { last_cmd = live.imrc_cmd; cmd_since = now; counted = false; }
    bool miss = false;
    if (fresh && live.imrc_cmd == 1 && live.imrc_pos == 1 && !counted) { live.imrc_opens++; live.imrc_open_rpm = live.rpm; counted = true; }
    if (fresh && live.imrc_cmd == 1 && live.imrc_pos != 1 && now - cmd_since > 1500) {
      miss = true;
      if (!counted) { live.imrc_misses++; counted = true; }
    }
    if (fresh && live.imrc_cmd == 0 && live.imrc_pos == 1 && now - cmd_since > 3000) miss = true;
    set(AL_IMRC, miss, 500);
  }
  // Oil change due: shown with the engine running so it's seen at the start of a drive.
  set(AL_OIL_DUE, running && (settings.odo_mi - settings.oil_at_mi) >= settings.oil_interval_mi, 3000);
  if (live.alert_test_until && (int32_t)(live.alert_test_until - now) > 0) a = 0x3FFF; else live.alert_test_until = 0;
  live.alerts = a;

  // ---- Learn the torque curve (G sensor, full throttle, 2nd-4th so 1st-gear wheelspin stays out) ----
  if (live.wot && g >= 2 && g <= 4 && imu_ready() && !isnan(live.g_long) && live.g_long > 0.05f && live.rpm >= 2000 && live.rpm < 7000) {
    int b = (int)lroundf((live.rpm - 2000.0f) / 250.0f);
    if (b >= 0 && b < TQ_BINS) {
      float v = live.g_long / GEAR_RATIOS[g - 1];
      tq[b] = tq_n[b] ? tq[b] + 0.05f * (v - tq[b]) : v;
      if (tq_n[b] < 60000) tq_n[b]++;
    }
  }

  // ---- Full-throttle pull summary ----
  // A pull keeps going through upshifts: lifting for a shift for under 2.5 s doesn't end it.
  static uint32_t pull_start = 0, last_wot = 0;
  auto lo = [](float& m, float v) { if (!isnan(v) && (isnan(m) || v < m)) m = v; };
  auto hi = [](float& m, float v) { if (!isnan(v) && (isnan(m) || v > m)) m = v; };
  if (live.wot && engine_data) {
    if (!pull_open) {
      pull_open = true; pull_start = now;
      live.pull_rpm_lo = live.pull_rpm_hi = live.pull_afr_rich = live.pull_afr_lean = NAN;
      live.pull_spk_lo = live.pull_spk_hi = live.pull_iat_hi = live.pull_oil_lo = NAN;
      live.pull_fp_lo = live.pull_fp_hi = live.pull_boost_hi = NAN;
      live.ps_n = 0; live.ps_short = 0;
    }
    last_wot = now;
    lo(live.pull_rpm_lo, live.rpm); hi(live.pull_rpm_hi, live.rpm);
    lo(live.pull_afr_rich, live.afr); hi(live.pull_afr_lean, live.afr);
    lo(live.pull_spk_lo, live.spark_deg); hi(live.pull_spk_hi, live.spark_deg);
    hi(live.pull_iat_hi, live.iat_f); lo(live.pull_oil_lo, live.oil_psi);
    lo(live.pull_fp_lo, live.fuel_psi); hi(live.pull_fp_hi, live.fuel_psi); hi(live.pull_boost_hi, live.boost_psi);
  } else if (pull_open && now - last_wot > 2500) {
    pull_open = false;
    live.pull_secs = (last_wot - pull_start) / 1000.0f;
    if (live.pull_secs > 1.5f) { live.pull_count++; log_pull(); }
  }

  if (now - last_save_ms > 60000) { last_save_ms = now; settings_save(); }
}
