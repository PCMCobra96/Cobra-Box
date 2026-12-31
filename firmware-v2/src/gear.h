// Which gear the car is in, from engine RPM and the PCM's road speed. No clutch or gear switch needed.
//
// Why RPM / MPH alone isn't enough: the PCM smooths its speed reading, so it runs about 3/4 of a second behind the
// engine (measured on 58 pulls in the owner's logs: 0.08 s plus a 0.70 s filter). Gaining 8 mph per second that's
// 6 mph, and RPM / MPH lands between two gears. After a shift the old speed is compared with the new RPM, same problem.
//
// So this runs six guesses side by side: 1st to 5th, and "clutch in or neutral". Each one keeps its own estimate of
// the real road speed (a Kalman filter: speed, acceleration, and what the PCM's smoothed reading should say by now).
// In a gear, RPM gives the road speed at once, so that guess is marked down when RPM or the PCM's speed doesn't fit it.
// "Clutch in" fits any RPM, but pays a fixed price for that. The guess with the fewest marks wins.
#pragma once
#include <math.h>
#include <stdint.h>

class GearFinder {
 public:
  GearFinder() { reset(); }
  void ratios(const float rpm_per_mph[5]) { for (int g = 0; g < 5; g++) nv[g + 1] = rpm_per_mph[g]; }  // [0] = 1st
  void on_rpm(float rpm, uint32_t ms);      // each new RPM reading
  void on_mph(float mph, uint32_t ms);      // each new speed reading
  void reset();

  int gear;                                 // gear engaged now, 0 = clutch in, neutral, stopped or not known yet
  int shown;                                // for the driver: the last gear stays up during a shift, 0 = neutral or stopped
  float mph_now, accel;                     // road speed without the PCM's delay, and mph per second
  uint32_t since_ms;                        // when `gear` last changed
  // The last change of gear, exact to one RPM reading (valid while gear > 0):
  int from_gear;                            // gear before this one, 0 = none (from a stop, or out of gear over 3 s)
  uint32_t out_ms, in_ms;                   // last reading in the old gear, first reading in this one
  float out_rpm, out_mph;                   // RPM and speed at out_ms
  float pre_rpm, pre_mph;                   // RPM and speed at the last reading before this gear took hold

  struct Guess {
    float cost;                             // marks against it
    float v, a, y;                          // road speed, acceleration, the PCM's smoothed speed
    float vv, va, vy, aa, ay, yy;           // how unsure each of those is
    bool real; uint32_t odd_ms;             // RPM has moved like a car in this gear, and when it last didn't
    int from; uint32_t out_ms, in_ms;
    float out_rpm, out_mph, pre_rpm, pre_mph;
  };

 private:
  Guess h[6];
  float nv[6] = {0, 163.7f, 99.1f, 67.1f, 50.0f, 36.0f};
  float last_rpm; uint32_t now_ms, rpm_ms, mph_ms, seen_ms; int stopped;
  bool launched;                            // moving off from a stop, 1st not locked up yet
  bool coasting;                            // rolling out of gear at idle
  float flat_rpm, flat_mph; uint32_t flat_ms;   // RPM hasn't moved from flat_rpm since flat_ms, and the speed it had shortly after
  void hold_free();
  void start(float mph, float unsure);
  void move_on(uint32_t ms);
  void settle(uint32_t ms);
};
