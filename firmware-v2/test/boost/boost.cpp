#include "boost.h"
#include <stdio.h>
int bad = 0;
void near(const char* what, float got, float want, float tol) {
  bool ok = isnan(want) ? isnan(got) : fabsf(got - want) <= tol;
  printf("%s %s: %.3f (want %.3f)\n", ok ? "PASS" : "FAIL", what, got, want); if (!ok) bad++;
}
// Feeds `secs` of 40 readings a second, returns the last learned value.
float run(BaroLearn& b, float psia, bool off, float secs, uint32_t& t, float ripple = 0) {
  float got = NAN;
  for (int i = 0; i < secs * 40; i++, t += 25) { float r = b.feed(psia + ((i & 1) ? ripple : -ripple), off, t); if (!isnan(r)) got = r; }
  return got;
}
int main() {
  // AEM's own table for the 50 psi absolute sensor (gauge psi at sea level = absolute - 14.7).
  const float T[][2] = {{0.5, -14.7}, {1, -8.45}, {1.75, 0.925}, {2.5, 10.3}, {3.25, 19.675}, {4.5, 35.3}};
  for (auto& r : T) near("AEM table", map_psia_from_volts(r[0], 5.0f) - 14.7f, r[1], 0.01f);
  near("supply 4.75 V, same pressure", map_psia_from_volts(1.75f * 0.95f, 4.75f) - 14.7f, 0.925f, 0.01f);
  near("supply reading missing", map_psia_from_volts(2.5f, NAN) - 14.7f, 10.3f, 0.01f);
  near("unplugged", map_psia_from_volts(0.02f, 5), NAN, 0);
  near("shorted to 5 V", map_psia_from_volts(4.98f, 5), NAN, 0);
  uint32_t t = 1000; BaroLearn b;
  near("engine off, sea level", run(b, 14.6f, true, 3, t), 14.6f, 0.02f);
  near("engine off, 5,000 ft", run(b, 12.2f, true, 3, t), 12.2f, 0.02f);
  near("idle vacuum at power-up is not outside air", run(b, 6.5f, true, 10, t), NAN, 0);
  near("boost at power-up is not outside air", run(b, 20.0f, true, 10, t), NAN, 0);
  near("shaky pressure is refused", run(b, 14.0f, true, 10, t, 0.5f), NAN, 0);
  near("engine running is refused", run(b, 14.6f, false, 10, t), NAN, 0);
  near("under 2 s is refused", run(b, 14.6f, true, 1.5f, t), NAN, 0);
  printf(bad ? "%d FAILED\n" : "all passed\n", bad); return bad != 0;
}
