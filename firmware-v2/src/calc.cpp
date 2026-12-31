// Derived values: fuel flow, MPG, tank level, gear and RPM at each shift.
#include "box.h"
#include "gear.h"
#include <Preferences.h>
#include <Wire.h>

Live live;
Settings settings;

namespace {
Preferences prefs;
uint32_t last_ms = 0, last_save_ms = 0;
// Shift tracking
GearFinder gears;
int held_gear = 0;           // last gear that stayed in for a while
uint32_t left_gear_ms = 0;   // last reading in that gear
// The last 2 seconds or so of RPM readings, to find the one right before the clutch went in.
struct RpmAt { uint32_t ms; float rpm; };
RpmAt rpm_log[20] = {}; int rpm_log_n = 0;
float ds_sum = 0;
bool pull_open = false;      // a full-throttle pull is in progress (through its upshifts)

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
  // Older versions learned the tire size from speed readings that ran late, so a saved value can be off. Start over then.
  if (!(settings.tire_revs_mile >= TIRE_REVS_LO && settings.tire_revs_mile <= TIRE_REVS_HI)) settings.tire_revs_mile = DEFAULT_TIRE_REVS_PER_MILE;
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

// Every new RPM and speed reading goes to the gear finder with the time it came in.
static void gear_feed() {
  static uint32_t rpm_seen = 0, mph_seen = 0;
  if (live.rpm_ms != rpm_seen) {
    rpm_seen = live.rpm_ms;
    float nv[5]; for (int g = 1; g <= 5; g++) nv[g - 1] = nv_expected(g);
    gears.ratios(nv);
    gears.on_rpm(live.rpm, live.rpm_ms);
    if (!rpm_log_n || live.rpm_ms - rpm_log[(rpm_log_n - 1) % 20].ms >= 80) rpm_log[rpm_log_n++ % 20] = {live.rpm_ms, live.rpm};
  }
  if (live.mph_ms != mph_seen) { mph_seen = live.mph_ms; gears.on_mph(live.mph, live.mph_ms); }
}

// Upshift RPM: with the clutch in and the throttle shut RPM drops far quicker than it can in gear. The highest reading
// that such a drop started from, in the 1.5 s before the new gear took hold, is the last one before the clutch went in.
// `climb` = how much further RPM got before the clutch, on average (half a reading's worth).
static float upshift_rpm(uint32_t in_ms, float* climb) {
  const float DROP = 700;                              // RPM per second
  float found = NAN; *climb = 0;
  for (int k = rpm_log_n - 1; k > 0 && k > rpm_log_n - 19; k--) {
    const RpmAt &b = rpm_log[k % 20], &a = rpm_log[(k - 1) % 20];     // a, then b
    if ((int32_t)(b.ms - in_ms) > 0) continue;
    if (in_ms - a.ms > 1500) break;
    if ((a.rpm - b.rpm) * 1000.0f / (b.ms - a.ms) > DROP && !(a.rpm <= found)) {
      found = a.rpm;
      float before = k > 1 && k > rpm_log_n - 18 ? rpm_log[(k - 2) % 20].rpm : NAN;
      *climb = before < a.rpm ? (a.rpm - before) * 0.5f : 0;
    }
  }
  return found;
}

void calc_loop() {
  gear_feed();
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
  bool gear_ok = engine_data && live.rpm_ms && now - live.rpm_ms < 3000 && live.mph_ms && now - live.mph_ms < 3000;
  int g = gear_ok ? gears.gear : 0;
  live.gear = g;
  live.gear_shown = gear_ok ? gears.shown : 0;
  {
    // Advice changes only after it has been steady for 1.5 s.
    static int eco_cand = 0; static uint32_t eco_since = 0;
    int e = engine_data ? eco_advice(live.rpm, gears.mph_now, live.tp_pct, g) : 0;
    if (e != eco_cand) { eco_cand = e; eco_since = now; }
    if (now - eco_since > 1500 || e == 0) live.eco_gear = e;
  }

  // Learn the real tire size (about a minute to settle) from steady cruising in 3rd to 5th. The PCM's speed is late,
  // so what the car gained since then is added back, and hard acceleration or braking doesn't count.
  if (g >= 3 && now - gears.in_ms > 2000 && !isnan(live.tp_pct) && live.tp_pct > 5 && live.tp_pct < 40 && live.mph > 25 && fabsf(gears.accel) < 1.0f) {
    float implied = live.rpm / (live.mph + 0.31f + 0.78f * gears.accel) * 60.0f / (GEAR_RATIOS[g - 1] * AXLE_RATIO);
    if (implied > TIRE_REVS_LO && implied < TIRE_REVS_HI) live.tire_revs_mile += 0.002f * (implied - live.tire_revs_mile);
  }

  bool stable = g > 0 && now - gears.since_ms > (live.rpm < 1500 ? 1500u : 700u);   // a gear RPM only passes on the way to idle isn't a shift
  if (held_gear > 0 && g == held_gear) {
    left_gear_ms = live.rpm_ms;
  }
  if (stable && g != held_gear) {
    if (gears.from_gear == held_gear) left_gear_ms = gears.out_ms;     // exact, also when it only became clear a moment later
    float climb, up_rpm = upshift_rpm(gears.in_ms, &climb);
    if (isnan(up_rpm)) up_rpm = gears.out_rpm;
    // Upshift = new gear is one or two higher and the clutch gap was under 2.5 s.
    if (held_gear > 0 && g > held_gear && (int32_t)(gears.in_ms - left_gear_ms) < 2500 && up_rpm > 2000) {
      live.shift_from = held_gear; live.shift_to = g;
      live.shift_rpm = up_rpm; live.shift_mph = up_rpm / nv_expected(held_gear);
      live.shift_ms = now; live.shift_count++;
      log_shift(true);
      // Part of a full-throttle pull? Add it to the short-shift report. The clutch went in some
      // time after the last OBD reading, so add half a reading's worth of RPM climb.
      if (pull_open && live.ps_n < 4) {
        int k = live.ps_n++;
        live.ps_from[k] = held_gear;
        live.ps_rpm[k] = min(REV_LIMIT, up_rpm + climb);
        live.ps_target[k] = shift_target(held_gear);
        if (live.ps_rpm[k] < live.ps_target[k] - SHORT_SHIFT_MARGIN) live.ps_short++;
      }
    }
    // Downshift = new gear lower, clutch gap under 3 s, car still rolling.
    // Score: 100 when the RPM just before engagement was right on what the lower gear needs,
    // dropping to 0 at 30% off. Positive error = over-revved, negative = under (the car lurches).
    // Under 1500 RPM isn't a rev match: it's the engine idling while the car rolls down past a lower gear's speed.
    // With the clutch switch, use the engine and road speed at the moment the pedal came up instead.
    float pre_rpm = gears.pre_rpm, pre_mph = gears.pre_mph;   // the last reading before this gear took hold
    if (live.clutch_ok && live.clutch_up_ms && now - live.clutch_up_ms < 1500 && !isnan(live.clutch_up_rpm) && !isnan(live.clutch_up_mph)) {
      pre_rpm = live.clutch_up_rpm; pre_mph = live.clutch_up_mph;
    }
    if (held_gear > 0 && g < held_gear && (int32_t)(gears.in_ms - left_gear_ms) < 3000 && !isnan(pre_mph) && pre_mph > 8 && !isnan(pre_rpm) && pre_rpm > 1500) {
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
  set(AL_LEAN_WOT, live.wot && now - wot_since > 500 && live.rpm > 3000 && !isnan(live.afr) && live.afr > 13.2f, 400);
  // Oil: under 10 psi per 1000 RPM, never under 10 psi, once the engine is running.
  set(AL_OIL_LOW, running && !isnan(live.oil_psi) && live.oil_psi < max(10.0f, live.rpm / 100.0f), 700);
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
  set(AL_MISFIRE, running && live.mis_cyl > 0, 0);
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
      live.pull_fp_lo = live.pull_fp_hi = NAN;
      live.ps_n = 0; live.ps_short = 0;
    }
    last_wot = now;
    lo(live.pull_rpm_lo, live.rpm); hi(live.pull_rpm_hi, live.rpm);
    lo(live.pull_afr_rich, live.afr); hi(live.pull_afr_lean, live.afr);
    lo(live.pull_spk_lo, live.spark_deg); hi(live.pull_spk_hi, live.spark_deg);
    hi(live.pull_iat_hi, live.iat_f); lo(live.pull_oil_lo, live.oil_psi);
    lo(live.pull_fp_lo, live.fuel_psi); hi(live.pull_fp_hi, live.fuel_psi);
  } else if (pull_open && now - last_wot > 2500) {
    pull_open = false;
    live.pull_secs = (last_wot - pull_start) / 1000.0f;
    if (live.pull_secs > 1.5f) { live.pull_count++; log_pull(); }
  }

  if (now - last_save_ms > 60000) { last_save_ms = now; settings_save(); }
}
