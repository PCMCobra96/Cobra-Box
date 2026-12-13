// GPS: SparkFun NEO-M9N (Qwiic) on the same I2C chain as the ADC and G sensor, address 0x42.
// Set up at every boot for 20 position fixes a second, automotive mode, binary UBX-NAV-PVT only.
// Its speed comes 20 times a second (the PCM gives 3 or 4), so the performance timer uses it
// whenever it has a good fix. It also adds latitude/longitude to the logs for route maps.
// No library needed: the u-blox I2C stream is read and parsed here.
#include "box.h"
#include <Wire.h>

namespace {
constexpr uint8_t ADDR = 0x42;
bool found = false;
uint32_t last_poll = 0, last_cfg = 0;
// UBX parser
uint8_t buf[100]; int pos = 0; uint16_t plen = 0; uint8_t cls = 0, id = 0, cka = 0, ckb = 0; int state = 0;

void send_ubx(uint8_t c, uint8_t i, const uint8_t* p, uint16_t n) {
  uint8_t a = 0, b = 0;
  auto ck = [&](uint8_t x) { a += x; b += a; };
  Wire.beginTransmission(ADDR);
  Wire.write(0xB5); Wire.write(0x62);
  uint8_t hdr[4] = {c, i, (uint8_t)(n & 0xFF), (uint8_t)(n >> 8)};
  for (uint8_t x : hdr) { Wire.write(x); ck(x); }
  for (uint16_t k = 0; k < n; k++) { Wire.write(p[k]); ck(p[k]); }
  Wire.write(a); Wire.write(b);
  Wire.endTransmission();
}

// UBX-CFG-VALSET, RAM layer: rate 50 ms, automotive model, NAV-PVT on I2C, NMEA off on I2C.
void configure() {
  const uint8_t p[] = {
    0x00, 0x01, 0x00, 0x00,                               // version 0, layer RAM
    0x01, 0x00, 0x21, 0x30, 50, 0,                        // CFG-RATE-MEAS = 50 ms (20 Hz)
    0x21, 0x00, 0x11, 0x20, 4,                            // CFG-NAVSPG-DYNMODEL = automotive
    0x06, 0x00, 0x91, 0x20, 1,                            // CFG-MSGOUT-UBX_NAV_PVT_I2C = every fix
    0x02, 0x00, 0x72, 0x10, 0,                            // CFG-I2COUTPROT-NMEA = off
  };
  send_ubx(0x06, 0x8A, p, sizeof p);
}

int32_t i4(int o) { return (int32_t)(buf[o] | (buf[o + 1] << 8) | (buf[o + 2] << 16) | ((uint32_t)buf[o + 3] << 24)); }
uint32_t u4(int o) { return (uint32_t)i4(o); }

void on_pvt() {
  uint8_t fix = buf[20], flags = buf[21];
  live.gps_sats = buf[23];
  live.gps_fix = (fix == 3 || fix == 4) && (flags & 0x01);   // 3D fix and gnssFixOK
  if (!live.gps_fix) return;
  live.gps_lat = i4(28) * 1e-7;
  live.gps_lon = i4(24) * 1e-7;
  live.gps_mph = i4(60) * 0.00223694f;                        // mm/s -> mph
  live.gps_sacc_mph = u4(68) * 0.00223694f;
  live.gps_heading = i4(64) * 1e-5f;
  live.gps_ms = millis();
}

void feed(uint8_t c) {
  switch (state) {
    case 0: state = (c == 0xB5) ? 1 : 0; break;
    case 1: state = (c == 0x62) ? 2 : (c == 0xB5 ? 1 : 0); break;
    case 2: cls = c; cka = ckb = 0; cka += c; ckb += cka; state = 3; break;
    case 3: id = c; cka += c; ckb += cka; state = 4; break;
    case 4: plen = c; cka += c; ckb += cka; state = 5; break;
    case 5: plen |= c << 8; cka += c; ckb += cka; pos = 0; state = plen ? 6 : 7; break;
    case 6: if (pos < (int)sizeof buf) buf[pos] = c; pos++; cka += c; ckb += cka; if (pos >= plen) state = 7; break;
    case 7: state = (c == cka) ? 8 : 0; break;
    case 8:
      if (c == ckb && cls == 0x01 && id == 0x07 && plen == 92) on_pvt();
      state = 0; break;
  }
}
}  // namespace

bool gps_ok() { return found; }
// Good enough to time runs: 3D fix, fresh (under 0.3 s old), speed accuracy better than 1 mph.
bool gps_good() { return found && live.gps_fix && millis() - live.gps_ms < 300 && live.gps_sacc_mph < 1.0f; }

void gps_begin() {
  Wire.setClock(400000);   // ADC, G sensor and GPS all handle fast-mode I2C
  Wire.beginTransmission(ADDR);
  found = Wire.endTransmission() == 0;
  if (found) { configure(); last_cfg = millis(); }
}

void gps_loop() {
  uint32_t now = millis();
  if (!found) {   // plugged in later, or slow to wake: look again every 5 s
    if (now - last_cfg > 5000) { last_cfg = now; gps_begin(); }
    return;
  }
  if (now - last_poll < 10) return;
  last_poll = now;
  Wire.beginTransmission(ADDR); Wire.write(0xFD);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((int)ADDR, 2) != 2) return;
  uint16_t avail = (Wire.read() << 8) | Wire.read();
  if (avail == 0xFFFF) return;
  int rounds = 0;
  while (avail > 0 && rounds++ < 4) {            // up to 256 bytes per pass keeps the loop quick
    int n = min((int)avail, 64);
    if (Wire.requestFrom((int)ADDR, n) != n) return;
    for (int k = 0; k < n; k++) feed(Wire.read());
    avail -= n;
  }
  // The GPS loses its settings if it browns out on cranking: resend them if no fixes for 10 s.
  if (now - last_cfg > 10000 && (!live.gps_ms || now - live.gps_ms > 10000)) { configure(); last_cfg = now; }
}
