// Clutch pedal switch on GPIO42, through the same 22k/10k divider and 3.3 V zener as the fan and
// A/C inputs. Tap a wire at the clutch pedal switch that changes between 12 V and 0 V when you
// press the pedal with the key on (check with a meter first).
//
// Which level means "pressed" is learned by itself: the level seen while cruising steadily in
// gear (engine and wheel speed locked together) is "released". Until that has happened once,
// clutch_ok stays false and the shift and launch scores keep using OBD timing alone.
#include "box.h"
#include <Preferences.h>

namespace {
int level_released = -1;          // 0 or 1 once learned
int cnt = 0;                      // debounce counter
bool raw_state = false;
uint32_t last_ms = 0, in_gear_since = 0;
bool was_in = false;
}

void clutch_begin() {
  pinMode(PIN_IN_CLUTCH, INPUT);
  Preferences p; p.begin("clutch", true); level_released = p.getInt("rel", -1); p.end();
}

void clutch_loop() {
  uint32_t now = millis();
  if (now - last_ms < 5) return;   // 5 ms steps, 25 ms debounce: fast enough to catch a quick shift
  last_ms = now;
  bool hi = digitalRead(PIN_IN_CLUTCH) == HIGH;
  cnt = constrain(cnt + (hi ? 1 : -1), 0, 5);
  if (cnt == 5) raw_state = true; else if (cnt == 0) raw_state = false;

  // Learn "released" after 5 s locked in 3rd, 4th or 5th above 25 mph.
  if (live.gear >= 3 && !isnan(live.mph) && live.mph > 25) {
    if (!in_gear_since) in_gear_since = now;
    if (now - in_gear_since > 5000 && level_released != (int)raw_state) {
      level_released = raw_state;
      Preferences p; p.begin("clutch", false); p.putInt("rel", level_released); p.end();
    }
  } else in_gear_since = 0;

  live.clutch_ok = level_released >= 0;
  live.clutch_in = live.clutch_ok && (int)raw_state != level_released;
  if (live.clutch_ok && was_in && !live.clutch_in) {   // pedal just came up: note engine and road speed
    live.clutch_up_ms = now; live.clutch_up_rpm = live.rpm;
    live.clutch_up_mph = gps_good() ? live.gps_mph : live.mph;
  }
  if (live.clutch_in && !was_in) live.clutch_down_ms = now;
  was_in = live.clutch_in;
}
