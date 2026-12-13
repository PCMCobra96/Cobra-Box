// ADC readings: fuel sender, AEM oil pressure, AEM wideband, battery.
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

// Non-blocking reads: start a conversion, come back when it's done (a blocking read waits ~1 ms per reading,
// 120 times a second, with the whole box stopped).
const uint16_t MUX[4] = {ADS1X15_REG_CONFIG_MUX_SINGLE_0, ADS1X15_REG_CONFIG_MUX_SINGLE_1,
                         ADS1X15_REG_CONFIG_MUX_SINGLE_2, ADS1X15_REG_CONFIG_MUX_SINGLE_3};
bool busy = false, busy2 = false;
}

void analog_begin() {
  Wire.begin(PIN_SDA, PIN_SCL);
  ok = ads.begin(0x48);
  if (ok) { ads.setGain(GAIN_ONE); ads.setDataRate(ADC_RATE); }  // +/-4.096 V range
  ok2 = ads2.begin(ADC2_ADDR);
  if (ok2) { ads2.setGain(GAIN_ONE); ads2.setDataRate(RATE_ADS1015_1600SPS); }
}

bool analog_ok() { return ok; }
bool analog2_ok() { return ok2; }

void analog_loop() {
  uint32_t now = millis();
  // Fuel pressure: 40 readings a second, light smoothing (about 0.1 s) so pump pulsing doesn't hide a real drop.
  if (ok2) {
    if (!busy2 && now - last2_ms >= 25) { last2_ms = now; ads2.startADCReading(MUX[ADC2_CH_FUELP], false); busy2 = true; }
    else if (busy2 && now - last2_ms > 50) busy2 = false;
    else if (busy2 && ads2.conversionComplete()) {
      busy2 = false;
      float v = ads2.computeVolts(ads2.getLastConversionResults()) * DIV_SIGNAL;
      if (v < 0.3f || v > 4.9f) live.fuel_psi = NAN;    // unplugged or shorted
      else {
        float p = max(0.0f, (v - 0.5f) * FUELP_PSI_PER_V);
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
  switch (ch) {
    case ADC_CH_FUEL: {
      float v = raw * DIV_FUEL;
      // Heavy smoothing: fuel slosh in corners and under braking swings the sender for seconds.
      smooth_fuel = isnan(smooth_fuel) ? v : smooth_fuel + 0.002f * (v - smooth_fuel);
      live.fuel_v = smooth_fuel;
      break;
    }
    case ADC_CH_OIL: {
      float v = raw * DIV_SIGNAL;
      live.oil_psi = (v < 0.3f) ? NAN : max(0.0f, (v - 0.5f) * 25.0f);  // 0.5 V = 0 psi, 4.5 V = 100 psi
      break;
    }
    case ADC_CH_WB: {
      float v = raw * DIV_SIGNAL;
      live.wb_v = v;
      float lam = settings.wb_slope * v + settings.wb_offset;
      live.afr = (v > 0.2f && v < 4.9f) ? lam * STOICH_AFR : NAN;
      break;
    }
    case ADC_CH_VBAT:
      live.vbat = raw * DIV_VBAT;
      break;
  }
  ch = (ch + 1) % 4;
}
