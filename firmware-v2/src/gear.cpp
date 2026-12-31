#include "gear.h"

namespace {
// Values picked by running 2.3 hours of the owner's drive logs through this code (README, v2.7).
constexpr float LAG_S = 0.08f, TAU_S = 0.70f;  // the PCM's speed: this much later, through a filter this slow
constexpr float ACCEL_SD = 2.1f, ACCEL_S = 1.8f;  // mph per second the car normally gains or loses, and how long that lasts
constexpr float MPH_SD = 0.2f;  // mph, how far the PCM's speed is normally off
constexpr float RPM_SD = 0.7f, RPM_PCT = 0.035f;  // mph and share of speed that RPM / ratio is normally off in gear
constexpr float FREE_COST = 1.85f;  // marks per RPM reading for "clutch in"
constexpr float CLUTCH_OUT = 0.1f, CLUTCH_IN = 8.0f, QUICK_SHIFT = 0.1f;  // a gear taking hold, letting go, swapping between two readings
constexpr float MAX_MARK = 50.0f, COST_CAP = 60.0f;  // most one reading can add, most a guess can fall behind
// With the clutch in, RPM falls right through the next gear's ratio but doesn't stay there. So a gear only counts once RPM
// has moved from one reading to the next the way a car can: mph, plus mph per second between the readings.
// At idle speeds it has to keep doing that for IDLE_PROOF seconds: RPM settling to idle passes slowly.
constexpr float REAL_MPH = 0.5f, REAL_RATE = 10.0f, IDLE_PROOF = 0.5f;
// Rolling to a stop out of gear, the engine idles at 950 to 1,450 and passes every gear's idle speed on the way down, so
// it looks like 3-2-1. The giveaway: RPM stays put (within FLAT_RPM) and the speed still drops. The first FLAT_S doesn't count,
// that's the PCM's speed catching up. After FALL mph it's out of gear, until RPM moves by MOVED_RPM.
constexpr float IDLE_TOP = 1500.0f, FLAT_RPM = 60.0f, FLAT_S = 0.6f, FALL = 1.9f, MOVED_RPM = 60.0f;
}  // namespace
constexpr float MIN_MPH = 1.5f;
constexpr uint32_t MIN_GAP_MS = 80, MAX_GAP_MS = 4000, HOLD_MS = 1500, NEUTRAL_MS = 3000;
static inline float least(float a, float b) { return a < b ? a : b; }

// One Kalman step for a reading of (hv * speed + hy * PCM speed). Returns the marks for how badly it fit.
static float fit(GearFinder::Guess& g, float hv, float hy, float reading, float sd2) {
  float cv = hv * g.vv + hy * g.vy, ca = hv * g.va + hy * g.ay, cy = hv * g.vy + hy * g.yy;
  float s = hv * cv + hy * cy + sd2, e = reading - (hv * g.v + hy * g.y);
  float marks = 0.5f * e * e / s + 0.5f * logf(s);
  float kv = cv / s, ka = ca / s, ky = cy / s;
  g.v += kv * e; g.a += ka * e; g.y += ky * e;
  g.vv -= kv * cv; g.va -= kv * ca; g.vy -= kv * cy; g.aa -= ka * ca; g.ay -= ka * cy; g.yy -= ky * cy;
  return least(marks, MAX_MARK);
}

void GearFinder::start(float mph, float unsure) {
  for (int s = 0; s < 6; s++) {
    h[s] = Guess();
    h[s].cost = s ? CLUTCH_OUT : 0; h[s].v = h[s].y = mph;
    h[s].vv = unsure * unsure; h[s].yy = 0.3f; h[s].aa = unsure > 1 ? ACCEL_SD * ACCEL_SD : 1.0f;
    h[s].out_rpm = h[s].out_mph = h[s].pre_rpm = h[s].pre_mph = NAN;
  }
}

void GearFinder::reset() {
  gear = shown = from_gear = 0; mph_now = accel = 0; since_ms = out_ms = in_ms = 0;
  out_rpm = out_mph = pre_rpm = pre_mph = last_rpm = flat_rpm = flat_mph = NAN;
  now_ms = rpm_ms = mph_ms = seen_ms = 0; stopped = 0; launched = coasting = false; flat_ms = 0;
  start(0, 1);
}

// Carry every guess forward to this moment.
void GearFinder::move_on(uint32_t ms) {
  int32_t d = now_ms ? (int32_t)(ms - now_ms) : 0;
  if (d <= 0) { if (!now_ms) now_ms = ms; return; }
  now_ms = ms;
  int n = d / 150 + 1;
  float dt = d / 1000.0f / n, k = expf(-dt / TAU_S), ka = expf(-dt / ACCEL_S), q = ACCEL_SD * ACCEL_SD * (1 - ka * ka);
  float yv = 1 - k, ya = dt - TAU_S + TAU_S * k;
  for (int s = 0; s < 6; s++) for (int i = 0; i < n; i++) {
    Guess& g = h[s]; const Guess o = g;
    g.v = o.v + o.a * dt; g.a = o.a * ka; g.y = yv * o.v + ya * o.a + k * o.y;
    float v_v = o.vv + dt * o.va, v_a = o.va + dt * o.aa, v_y = o.vy + dt * o.ay;  // new speed against the old three
    float y_v = yv * o.vv + ya * o.va + k * o.vy, y_a = yv * o.va + ya * o.aa + k * o.ay, y_y = yv * o.vy + ya * o.ay + k * o.yy;
    g.vv = v_v + dt * v_a + q * dt * dt / 3; g.va = ka * v_a + q * dt / 2; g.vy = yv * v_v + ya * v_a + k * v_y;
    g.aa = ka * ka * o.aa + q; g.ay = ka * y_a; g.yy = yv * y_v + ya * y_a + k * y_y + 0.02f * dt;
  }
}

void GearFinder::on_rpm(float rpm, uint32_t ms) {
  if (isnan(rpm) || (rpm_ms && ms - rpm_ms < MIN_GAP_MS)) return;
  if (rpm_ms && ms - rpm_ms > MAX_GAP_MS) reset();  // readings stopped for a while: start over
  move_on(ms);
  // Idling out of gear?
  if (coasting) {
    flat_rpm += (rpm - flat_rpm) * least(1, (ms - rpm_ms) / 1000.0f);
    if (rpm > IDLE_TOP || fabsf(rpm - flat_rpm) > MOVED_RPM) { coasting = false; flat_rpm = NAN; }
  } else if (rpm > IDLE_TOP) flat_rpm = NAN;
  else if (!(fabsf(rpm - flat_rpm) <= FLAT_RPM)) { flat_rpm = rpm; flat_ms = ms; flat_mph = NAN; }
  float dt = rpm_ms ? (ms - rpm_ms) / 1000.0f : 0;
  Guess n[6];
  for (int s = 0; s < 6; s++) {
    float best = 1e9f; int from = 0; Guess pick = h[0];
    for (int p = 0; p < 6; p++) {
      if (s && p && s != p && h[p].cost > h[0].cost + COST_CAP / 2) continue;       // no need to try
      Guess t = h[p];
      if (s != p) t.cost += s == 0 ? CLUTCH_IN : p == 0 ? CLUTCH_OUT : QUICK_SHIFT;
      if (s == 0) t.cost += FREE_COST;
      else {
        float sd = RPM_SD + RPM_PCT * (rpm / nv[s]);
        t.cost += fit(t, 1, 0, rpm / nv[s], sd * sd);
      }
      if (t.cost < best) { best = t.cost; from = p; pick = t; }
    }
    if (s == 0 || s != from) pick.real = s && dt >= 0.4f;  // readings too far apart to tell: take it as it comes
    else if (!pick.real) {
      if (dt < 0.4f && fabsf(rpm - last_rpm) / nv[s] >= REAL_MPH + REAL_RATE * dt) pick.odd_ms = ms;
      else pick.real = rpm >= IDLE_TOP || ms - pick.odd_ms >= IDLE_PROOF * 1000;
    }
    if (s != from) {
      if (from) { pick.from = from; pick.out_ms = rpm_ms; pick.out_rpm = last_rpm; pick.out_mph = h[from].v; }
      if (s) { pick.in_ms = pick.odd_ms = ms; pick.pre_rpm = last_rpm; pick.pre_mph = h[from].v; }
    }
    if (!s && pick.from && ms - pick.out_ms > NEUTRAL_MS) pick.from = 0;
    n[s] = pick;
  }
  for (int s = 0; s < 6; s++) h[s] = n[s];
  last_rpm = rpm; rpm_ms = ms;
  if (coasting) hold_free();
  settle(ms);
}

void GearFinder::on_mph(float mph, uint32_t ms) {
  if (isnan(mph) || (mph_ms && ms - mph_ms < MIN_GAP_MS)) return;
  bool first = !mph_ms;
  mph_ms = ms;
  float m = mph > 0 ? mph + 0.31f : 0;  // the PCM sends whole km/h, always rounded down
  if (first) { start(m, m > 0 ? 4 : 1); now_ms = ms; return; }
  move_on(ms);
  if (m <= 0) {
    if (++stopped >= 4) { start(0, 0.5f); launched = true; settle(ms); return; }   // standing still
  } else stopped = 0;
  if (!coasting && !isnan(flat_rpm) && ms - flat_ms > FLAT_S * 1000) {
    if (isnan(flat_mph) || m > flat_mph) flat_mph = m;
    if (flat_mph - m > FALL) { coasting = true; hold_free(); }
  }
  const float d = LAG_S / TAU_S;
  for (int s = 0; s < 6; s++) h[s].cost += fit(h[s], -d, 1 + d, m, MPH_SD * MPH_SD);
  if (h[0].v < 0) h[0].v = 0;
  settle(ms);
}

// Known to be out of gear: no gear can win until RPM moves.
void GearFinder::hold_free() { h[0].cost = 0; for (int s = 1; s < 6; s++) h[s].cost = COST_CAP; }

void GearFinder::settle(uint32_t ms) {
  int b = 0;
  for (int s = 1; s < 6; s++) if (h[s].cost < h[b].cost) b = s;
  float base = h[b].cost;
  if (!(fabsf(base) < 1e6f) || !(fabsf(h[b].v) < 1e4f)) { reset(); return; }                     // nonsense readings broke the math: start over
  if (h[gear].cost < base + 0.7f && (!gear || h[gear].real)) b = gear;  // near a tie, nothing changes
  for (int s = 0; s < 6; s++) h[s].cost = least(h[s].cost - base, COST_CAP);
  int g = b && h[b].real && h[b].v >= MIN_MPH ? b : 0;
  if (g != gear) { gear = g; since_ms = ms; }
  mph_now = h[b].v; accel = h[b].a;
  if (gear) {
    from_gear = h[b].from; out_ms = h[b].out_ms; in_ms = h[b].in_ms; out_rpm = h[b].out_rpm; out_mph = h[b].out_mph;
    pre_rpm = h[b].pre_rpm; pre_mph = h[b].pre_mph;
    shown = gear; seen_ms = ms; launched = false;
  } else if (stopped >= 4 || coasting) shown = 0;
  else if (launched) shown = mph_now >= MIN_MPH && !isnan(last_rpm) && last_rpm > nv[1] * mph_now ? 1 : 0;  // slipping the clutch off the line
  else if (shown && ms - seen_ms > HOLD_MS) shown = 0;
}
