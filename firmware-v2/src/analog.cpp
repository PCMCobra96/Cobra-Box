// ADC readings (firmware v2: same math as v1, plus the raw pin volts of every channel for the self-test).
// Board 1 (0x48): fuel sender, AEM oil pressure, AEM wideband tap, key-on 12 V. Board 2 (0x49): fuel pressure, 5 V rail.
// Works with an ADS1015 (SparkFun Qwiic 12-bit ADC, the default) or an ADS1115: set ADC_CHIP in platformio.ini.
// The taps only listen: 100k/100k dividers draw ~25 uA, so the gauges and the PCM read the same as before.
#include "box.h"
#include <Wire.h>
#include <Adafruit_ADS1X15.h>

namespace {
#if ADC_CHIP == 1115
Adafruit_ADS1115 ads;
#define ADC_RATE RATE_ADS1115_475SPS
#else
Adafruit_ADS1015 ads;          // 12-bit: 2 mV steps, plenty for these signals
#define ADC_RATE RATE_ADS1015_490SPS
#endif
bool ok = false;
Adafruit_ADS1015 ads2;         // second board: fuel pressure (+3 spare inputs)
bool ok2 = false;
uint32_t last2_ms = 0;
int ch = 0;
uint32_t last_ms = 0;
float smooth_fuel = NAN;
BaroLearn baro;
float raw_v[2][4] = {{NAN, NAN, NAN, NAN}, {NAN, NAN, NAN, NAN}};   // pin volts, before the dividers

// Non-blocking reads: start a conversion, come back when it's done (a blocking read waits ~1 ms per reading,
// 120 times a second, with the whole box stopped).
const uint16_t MUX[4] = {ADS1X15_REG_CONFIG_MUX_SINGLE_0, ADS1X15_REG_CONFIG_MUX_SINGLE_1,
                         ADS1X15_REG_CONFIG_MUX_SINGLE_2, ADS1X15_REG_CONFIG_MUX_SINGLE_3};
bool busy = false, busy2 = false;
int ch2 = ADC2_CH_FUELP, n2 = 0;
}

void analog_begin() {
  Wire.begin(PIN_SDA, PIN_SCL);
  ok = ads.begin(0x48);
  if (ok) { ads.setGain(GAIN_ONE); ads.setDataRate(ADC_RATE); }  // +/-4.096 V range
  ok2 = ads2.begin(ADC2_ADDR);
  if (ok2) { ads2.setGain(GAIN_ONE); ads2.setDataRate(RATE_ADS1015_1600SPS); }
}

bool analog_ok() { return ok; }
float analog_raw(int board, int c) { return (board >= 0 && board < 2 && c >= 0 && c < 4) ? raw_v[board][c] : NAN; }
bool analog2_ok() { return ok2; }

void analog_loop() {
  uint32_t now = millis();
  // v2: a board that was missing at power-up (loose Qwiic cable) is looked for again every 5 s.
  static uint32_t retry = 0;
  if ((!ok || !ok2) && now - retry > 5000) {
    retry = now;
    if (!ok && (ok = ads.begin(0x48))) { ads.setGain(GAIN_ONE); ads.setDataRate(ADC_RATE); Serial.println("ADC 1 (0x48) found"); }
    if (!ok2 && (ok2 = ads2.begin(ADC2_ADDR))) { ads2.setGain(GAIN_ONE); ads2.setDataRate(RATE_ADS1015_1600SPS); Serial.println("ADC 2 (0x49) found"); }
  }
  // Fuel pressure: 40 readings a second, light smoothing (about 0.1 s) so pump pulsing doesn't hide a real drop.
  if (ok2) {
    // A0 fuel pressure 40 times a second; every 20th reading is A1 (5 V rail) instead.
    if (!busy2 && now - last2_ms >= 25) {
      last2_ms = now; ch2 = (++n2 % 20 == 0) ? ADC2_CH_5V : ADC2_CH_FUELP;
      ads2.startADCReading(MUX[ch2], false); busy2 = true;
    }
    else if (busy2 && now - last2_ms > 50) busy2 = false;
    else if (busy2 && ads2.conversionComplete()) {
      busy2 = false;
      float pin = ads2.computeVolts(ads2.getLastConversionResults()); raw_v[1][ch2] = pin;
      float v = pin * DIV_SIGNAL;
      if (ch2 == ADC2_CH_5V) live.v5 = v;
      else if (settings.boost) {
        live.fuel_psi = NAN;
        float p = map_psia_from_volts(v, live.v5);
        live.map_psia = isnan(p) || isnan(live.map_psia) ? p : live.map_psia + 0.4f * (p - live.map_psia);   // ~0.05 s
        // Engine off: the PCM says 0 rpm, or (no PCM data yet) the first 15 s after power-up.
        bool pcm = live.obd_ok_ms && now - live.obd_ok_ms < 2000 && !isnan(live.rpm);
        float b = baro.feed(live.map_psia, pcm ? live.rpm < 1 : now < 15000, now);
        if (!isnan(b)) settings.baro_psia = b;    // saved with the other settings once a minute
        live.boost_psi = live.map_psia - settings.baro_psia;
      }
      else if (v < 0.3f || v > 4.9f) live.fuel_psi = NAN;    // unplugged or shorted
      else {
        // Ratiometric sender: 10-90 % of its supply = 0-100 psi. Assume 5.0 V if the rail reading looks wrong.
        float vs = (live.v5 >= 4.5f && live.v5 <= 5.5f) ? live.v5 : 5.0f;
        float p = max(0.0f, (v / vs - 0.1f) / 0.8f * 100.0f);
        live.fuel_psi = isnan(live.fuel_psi) ? p : live.fuel_psi + 0.25f * (p - live.fuel_psi);
      }
    }
  }
  if (!ok) return;
  if (!busy) {
    if (now - last_ms < 12) return;   // ~20 readings/s per channel
    last_ms = now; ads.startADCReading(MUX[ch], false); busy = true; return;
  }
  if (!ads.conversionComplete()) { if (now - last_ms > 50) busy = false; return; }   // lost reading: start again
  busy = false;
  const float raw = ads.computeVolts(ads.getLastConversionResults());
  raw_v[0][ch] = raw;
  switch (ch) {
    case ADC_CH_FUEL: {
      float v = raw * DIV_FUEL;
      // Heavy smoothing: fuel slosh in corners and under braking swings the sender for seconds.
      smooth_fuel = isnan(smooth_fuel) ? v : smooth_fuel + 0.002f * (v - smooth_fuel);
      live.fuel_v = smooth_fuel;
      // Is the sender wire real? A floating input wanders/decays; a real sender sits still when parked.
      // fuel_fast follows quickly; fuel_noise = raw spread over the last 3 s window.
      static float fmin = 99, fmax = -99; static uint32_t fwin = 0;
      live.fuel_fast = isnan(live.fuel_fast) ? v : live.fuel_fast + 0.1f * (v - live.fuel_fast);
      fmin = min(fmin, v); fmax = max(fmax, v);
      if (now - fwin > 3000) { live.fuel_noise = fmax - fmin; fmin = 99; fmax = -99; fwin = now; }
      break;
    }
    case ADC_CH_OIL: {
      float v = raw * settings.oil_div;
      live.oil_v = isnan(live.oil_v) ? v : live.oil_v + 0.2f * (v - live.oil_v);
      live.oil_psi = (v < 0.3f) ? NAN : max(0.0f, (v - settings.oil_v0) * settings.oil_k);  // default 0.5 V = 0, 4.5 V = 150 psi
      break;
    }
    case ADC_CH_WB: {
      float v = raw * DIV_SIGNAL;
      live.wb_v = v;
      // The PCM's own wideband reading (QH or OBD) wins while it's fresh; the box's tap is the fallback.
      if (live.afr_pcm_ms && now - live.afr_pcm_ms < 5000) break;   // OBD memory reads come every ~3 s
      float lam = settings.wb_slope * v + settings.wb_offset;
      // The WB tap was skipped (the PCM's own reading is used): an unwired pin floats to a fake AFR.
      live.afr = (settings.wb_tap && v > 0.2f && v < 4.9f) ? lam * STOICH_AFR : NAN;
      live.afr_src = 0;
      break;
    }
    case ADC_CH_VBAT:
      // Nothing on the key-on input (box on USB at the bench) floats to a fake ~20 V: no car reads over 17 V.
      live.vbat = raw * DIV_VBAT;
      if (live.vbat > 17.0f || live.vbat < 3.0f) live.vbat = NAN;
      // The PCM's own battery reading wins while it's fresh (no box tap needed).
      if (live.pcm_vbat_ms && now - live.pcm_vbat_ms < 10000 && live.pcm_vbat > 5.0f && live.pcm_vbat < 17.0f) live.vbat = live.pcm_vbat;
      break;
  }
  ch = (ch + 1) % 4;
}

void wb_from_pcm(float v, int src) {
  if (v < 0.2f || v > 4.9f) return;          // not a live wideband signal: leave it to the box's own tap
  if (src < live.afr_src && live.afr_pcm_ms && millis() - live.afr_pcm_ms < 600) return;   // QH beats OBD
  live.afr = (settings.wb_slope * v + settings.wb_offset) * STOICH_AFR;
  live.afr_src = src; live.afr_pcm_ms = millis();
}

String boost_zero() {
  if (!settings.boost) return "Boost sensor is off: send boost on first";
  if (isnan(live.map_psia)) return "No boost sensor signal";
  if (live.map_psia < 11.0f || live.map_psia > 15.5f) return "Not outside air pressure (" + String(live.map_psia, 1) + " psi absolute): turn the engine off first";
  settings.baro_psia = live.map_psia; settings_save();
  return "Boost zero set: outside air is " + String(settings.baro_psia, 2) + " psi";
}

// Self-test: read all 8 inputs now (blocking, ~10 ms). NAN for a board that isn't there.
void analog_read_all(float out[2][4]) {
  for (int b = 0; b < 2; b++) for (int c = 0; c < 4; c++) out[b][c] = NAN;
  if (ok) for (int c = 0; c < 4; c++) out[0][c] = ads.computeVolts(ads.readADC_SingleEnded(c));
  if (ok2) for (int c = 0; c < 4; c++) out[1][c] = ads2.computeVolts(ads2.readADC_SingleEnded(c));
  busy = busy2 = false;   // the loop's own conversion in flight was overwritten: start a fresh one
}
