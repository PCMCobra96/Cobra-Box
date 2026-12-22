// Boost from an absolute pressure (MAP) sensor. Pure math, no Arduino calls, so test/boost can run it on a PC.
// Sensor: AEM 30-2130-50 (or 30-2131-50). 0.5 V = full vacuum, 4.5 V = 50 psi absolute (35.3 psi of boost at sea level).
#pragma once
#include <math.h>
#include <stdint.h>

constexpr float MAP_FULL_PSIA = 50.0f;      // absolute psi at 4.5 V
constexpr float BARO_SEA_PSIA = 14.7f;      // used until the box has seen the engine off once

// Signal volts + supply volts -> absolute psi. NAN when the sensor is unplugged or shorted.
inline float map_psia_from_volts(float v, float supply) {
  if (isnan(v) || v < 0.3f || v > 4.9f) return NAN;
  float vs = (supply >= 4.5f && supply <= 5.5f) ? supply : 5.0f;   // the sensor's output follows its supply
  float p = (v / vs - 0.1f) / 0.8f * MAP_FULL_PSIA;
  return p < 0 ? 0 : p;
}

// Outside air pressure, read by the same sensor with the engine off (so altitude and sensor offset cancel out).
// Takes a new reading after 2 s of steady pressure that could be outside air (11.0-15.5 psi, up to about 8,000 ft).
// A running engine idles well under 11 psi absolute.
struct BaroLearn {
  float lo = 99, hi = -99, sum = 0; int n = 0; uint32_t since = 0;
  void restart() { lo = 99; hi = -99; sum = 0; n = 0; since = 0; }
  // Returns the new outside pressure, or NAN when there is nothing new.
  float feed(float psia, bool engine_off, uint32_t now) {
    if (!engine_off || isnan(psia) || psia < 11.0f || psia > 15.5f) { restart(); return NAN; }
    if (!n) since = now;
    if (psia < lo) lo = psia;
    if (psia > hi) hi = psia;
    sum += psia; n++;
    if (hi - lo > 0.3f) { restart(); return NAN; }
    if (now - since < 2000 || n < 20) return NAN;
    float b = sum / n; restart(); return b;
  }
};
