// Shared state and configuration for the Cobra phone box.
// 1996 Mustang Cobra (EEC-V, CDAN4), TKX 5-speed, 3.73 gears.
#pragma once
#include <Arduino.h>

// ---------------- Pins (Espressif ESP32-S3-DevKitC-1-N8R8) ----------------
// Avoided: strapping pins 0/3/45/46, PSRAM 35-37. Firmware v2 (Dec 19 2026): only what is really fitted.
// OBD-II UART board (SparkFun DEV-09555, STN1110) on Serial1. DB9 on the board -> SparkFun OBD cable -> car.
constexpr int PIN_OBD_RX = 18;   // S3 RX  <- OBD board TX
constexpr int PIN_OBD_TX = 17;   // S3 TX  -> OBD board RX
// ADS1015 x2 + LSM6DSO G sensor (I2C, Qwiic chain)
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;
// microSD breakout (SPI)
constexpr int PIN_SD_SCK = 12;
constexpr int PIN_SD_MOSI = 11;
constexpr int PIN_SD_MISO = 13;
constexpr int PIN_SD_CS = 10;
// Optional alarm buzzer (5 V active module) on GPIO41: harmless with nothing wired.
constexpr int PIN_BUZZER = 41;
// USB-A jack: native USB host on GPIO19 (D-, blue wire, Board 1 hole A3) / GPIO20 (D+, green, hole A4), jack VBUS on the 5 V rail.
// That side of the ESP32 has TWO ground pins at the USB end (rows 1-2): 19 = row 3, 20 = row 4 (checked Dec 19).
constexpr int PIN_USB_DM = 19;
constexpr int PIN_USB_DP = 20;
// Not fitted (removed in v2): body relays, fan / A/C / clutch wire inputs, GPS board.

// ---------------- ADS1015 channels (first board, I2C 0x48) ----------------
// A0 fuel sender (100k/22k), A1 oil sender (straight, or 100k/100k: settings.oil_div), A2 wideband tap (100k/100k,
// only used if settings.wb_tap), A3 key-on 12 V (100k/22k).
constexpr int ADC_CH_FUEL = 0;   // fuel gauge sender wire
constexpr int ADC_CH_OIL  = 1;   // AEM oil pressure sender signal (0.5-4.5 V)
constexpr int ADC_CH_WB   = 2;   // AEM wideband analog output (same wire the PCM reads on IEGR)
constexpr int ADC_CH_VBAT = 3;   // switched 12 V through a 100k/22k divider
// Second SparkFun Qwiic ADS1015 at I2C 0x49 (address jumper changed), on the Qwiic chain.
// A0: fuel pressure sender, 0.5-4.5 V = 0-100 psi, powered from the box 5 V rail, through a 100k/100k divider.
// A1: box 5 V rail through a 100k/100k divider (the fuel pressure sender is ratiometric to it).
// A2-A3: spare.
constexpr uint8_t ADC2_ADDR = 0x49;
constexpr int ADC2_CH_FUELP = 0;
constexpr int ADC2_CH_5V = 1;
constexpr float FUELP_PSI_PER_V = 25.0f;   // 100 psi over 4 V
constexpr float OIL_K_DEFAULT = 37.5f;      // AEM 0-150 psi sender: 0.5 V = 0, 4.5 V = 150 psi
constexpr float DIV_SIGNAL = 2.0f;           // 100k/100k (oil, wideband: 0-5 V signals)
constexpr float DIV_FUEL   = (100.0f + 22.0f) / 22.0f;  // 100k/22k: the fuel sender wire can sit near 12 V with the sender open
constexpr float DIV_VBAT   = (100.0f + 22.0f) / 22.0f;

// ---------------- Drivetrain ----------------
constexpr float GEAR_RATIOS[5] = {3.27f, 1.98f, 1.34f, 1.00f, 0.72f};  // Tremec TKX wide ratio
constexpr float AXLE_RATIO = 3.73f;
constexpr float DEFAULT_TIRE_REVS_PER_MILE = 805.0f; // measured from the drive logs; fine-tuned on the road
constexpr float TIRE_REVS_LO = 765.0f, TIRE_REVS_HI = 845.0f;   // 5% either way; anything outside is a bad lesson
constexpr float REV_LIMIT = 7000.0f;         // fuel-cut limiter in gear (NLMTHI, same in the race tune and stock)
constexpr float SHIFT_RPM_DEFAULT = 6500.0f; // full-throttle upshift target until the box learns the real one
constexpr float SHORT_SHIFT_MARGIN = 450.0f; // an upshift this far under target counts as a short shift

// ---------------- Fuel ----------------
constexpr float STOICH_AFR = 14.64f;
constexpr float GAS_GRAMS_PER_GALLON = 2800.0f;  // ~0.74 kg/L
constexpr float TANK_GALLONS = 15.4f;            // '96 Mustang tank

// ---------------- Live state ----------------
struct Live {
  // OBD-II (NAN = not read yet)
  float rpm = NAN, mph = NAN, maf_gs = NAN, tp_pct = NAN, load_pct = NAN;
  float spark_deg = NAN, ect_f = NAN, iat_f = NAN;
  float stft1 = NAN, ltft1 = NAN, stft2 = NAN, ltft2 = NAN, o2b1 = NAN, o2b2 = NAN;
  uint32_t obd_ok_ms = 0;          // last good OBD reply
  uint32_t rpm_ms = 0, mph_ms = 0; // when live.rpm / live.mph were last set (PCM or QH)
  uint32_t obd_hz = 0;             // PCM readings per second (answers when polling, packets when streaming)
  uint32_t pcm_flags_ms = 0;       // fan / A/C bits last read from PCM RAM 0x1016/0x1017 (then the wire inputs are ignored)
  int fuel_loop = -1;                    // 1 = closed loop (trims are real corrections), 0 = open loop, -1 = not read
  int knock_all = -1, knock_ctl = -1;   // test bin 1f+ knock counters (RAM 0x13FC/0x13FD), -1 = not read
  float pcm_vbat = NAN; uint32_t pcm_vbat_ms = 0;
  float wb_pcm_v = NAN;            // wideband volts as the PCM reads them (IEGR)            // battery volts as the PCM sees them (RAM 0x1088)
  uint32_t qh_ms = 0;              // last QuarterHorse sample (rpm/mph then come from it, 50 per second)
  uint32_t qh_samples = 0;         // samples written to the current QuarterHorse log
  // Analog
  float fuel_v = NAN, oil_psi = NAN, wb_v = NAN, afr = NAN, vbat = NAN;
  float oil_v = NAN;               // oil input volts (smoothed), for matching the gauge
  float fuel_fast = NAN, fuel_noise = NAN;  // quick fuel sender average + raw spread (3 s), to spot a floating input
  float v5 = NAN;                  // box 5 V rail (ADC 2 A1), for the ratiometric fuel pressure sender
  // Wideband source: the PCM's own IEGR reading (QuarterHorse 0xC1A4 or OBD memory read of register 0x01A4)
  // wins over the box's ADC tap. afr_src: 0 box ADC, 1 PCM over OBD, 2 QuarterHorse.
  int afr_src = 0; uint32_t afr_pcm_ms = 0;
  float fuel_psi = NAN;            // fuel rail pressure (second ADC), read 40 times a second
  float fp_wot_peak = NAN;         // highest fuel pressure in the first second of this WOT pull (the reference for the drop check)
  // Derived
  int gear = 0;                    // gear engaged right now, 0 = neutral / clutch in / unknown (gear.cpp)
  int gear_shown = 0;              // for the phone: the last gear stays up while the clutch is in for a shift
  int eco_gear = 0;                // gear for best fuel economy right now (0 = no advice: accelerating hard, coasting, stopped)
  float fuel_gph = NAN, mpg_inst = NAN, mpg_trip = NAN;
  float trip_miles = 0, trip_gal = 0;
  float fuel_gal = NAN;            // blended tank level
  float mpg_tank = NAN;            // this tank so far (miles / gallons burned since the last fill-up)
  float range_mi = NAN;            // miles to empty
  float trip_cost = NAN;           // fuel cost this drive, at the last pump price
  float tire_revs_mile = DEFAULT_TIRE_REVS_PER_MILE;
  // Last shift
  int shift_from = 0, shift_to = 0; float shift_rpm = NAN, shift_mph = NAN; uint32_t shift_ms = 0;
  uint32_t shift_count = 0;
  // Last downshift and how well it was rev-matched (score 0-100, 100 = engine was right on target RPM)
  int ds_from = 0, ds_to = 0; float ds_rpm = NAN, ds_target = NAN, ds_score = NAN; uint32_t ds_count = 0;
  float ds_avg = NAN;              // average score this drive
  bool wot = false;
  bool fan_lo = false, fan_hi = false, ac = false;
  // Performance timer (seconds, NAN = not reached this run)
  int run_state = 0;               // 0 waiting for a stop, 1 armed (stopped), 2 running, 3 done
  float t_0_30 = NAN, t_0_60 = NAN, t_0_100 = NAN, t_eighth = NAN, mph_eighth = NAN, t_quarter = NAN, mph_quarter = NAN;
  float t_30_70 = NAN;
  float run_elapsed = 0, run_feet = 0;
  float t_60ft = NAN;              // 60-foot time: the best single launch number
  // Launch from a stop (filled in during each timed run)
  float ln_rpm = NAN;              // RPM when the car started moving
  float ln_slip = NAN;             // seconds of clutch slip until the drivetrain locked up in 1st
  float ln_spin = 0;               // seconds of wheelspin after lock-up
  float ln_min_rpm = NAN;          // lowest RPM after the clutch hooked (bog check)
  float ln_score = NAN;            // 0-100
  int ln_tip = 0;                  // 0 good, 1 bogged, 2 wheelspin, 3 clutch out too slow, 4 slow overall
  bool quick_run = false;          // armed from the phone's 0-60 button
  bool clip_on = false;            // Start log pressed on the phone
  // G meter (Qwiic IMU in the box). NAN until the box knows which way is forward.
  float g_long = NAN, g_lat = NAN;  // + = speeding up / turning right, in g
  float g_acc_max = 0, g_brk_max = 0, g_lat_max = 0;   // peaks this drive
  uint32_t imu_start_ms = 0;       // moment the car started moving on a timed run (from the IMU)
  float ln_peak_g = NAN;           // peak forward g in the first 3 s of a run
  // GPS
  bool gps_fix = false; int gps_sats = 0;
  double gps_lat = NAN, gps_lon = NAN;
  float gps_mph = NAN, gps_sacc_mph = NAN, gps_heading = NAN; uint32_t gps_ms = 0;
  // Speed blended from the G sensor (100 Hz) and PCM speed (3-4 Hz). NAN until the G sensor is ready.
  float fused_mph = NAN; uint32_t fused_ms = 0;
  bool spin_imu = false;           // PCM speed running ahead of real speed: wheelspin
  uint32_t phone_loc_ms = 0;       // last location sent by the phone (used for the log when there is no GPS board)
  bool run_gps = false;
  int run_src = 0;                 // speed source of the last run: 0 PCM, 1 G sensor + PCM blend, 2 GPS            // the last/current timed run used GPS speed
  // Clutch pedal switch
  bool clutch_ok = false;          // polarity learned, input in use
  bool clutch_in = false;
  uint32_t clutch_up_ms = 0, clutch_down_ms = 0; float clutch_up_rpm = NAN, clutch_up_mph = NAN;
  // Safety alerts (bit flags, see AL_*) and the last full-throttle pull summary
  uint16_t alerts = 0;
  uint32_t alert_test_until = 0;
  // IMRC (intake runner plates), read straight from PCM RAM over OBD (mode 23 memory read, read-only).
  // RAM 0x1016 bit 4 = PCM commands the plates open (~3,250 rpm). RAM 0x0482 = plate position A/D:
  // the PCM calls 0.98-5.0 V closed and 0.49-0.88 V open. 0x0952/0x0954 bit 7 = IMRC fault A/B.
  int imrc_cmd = -1;               // -1 not read yet, 0 closed, 1 open
  float imrc_v = NAN;              // position signal, volts
  int imrc_pos = -1;               // -1 unknown, 0 closed, 1 open, 2 in between (neither window)
  uint8_t imrc_fault = 0;          // bit 0 = fault A, bit 1 = fault B
  bool imrc_dmr_ok = false;        // the PCM answers memory reads
  uint32_t imrc_ok_ms = 0;
  float imrc_open_rpm = NAN;       // RPM when the plates last read open after a command
  float imrc_timer_s = NAN;        // the PCM's own fault timer (RAM 0x1684, 1/8 s steps): it sets the fault at 5 s
  // Misfires per cylinder as the PCM counts them (RAM 0x1508.., read-only), added up since the box started.
  // Its monitor starts several minutes after the engine and only looks between 500 and 2,500 rpm.
  uint32_t mis_checked = 0;        // cylinder firings the PCM has checked
  uint32_t mis_total[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // cylinder 1 first
  int mis_cyl = 0;                 // cylinder with a steady misfire right now, 0 = none
  int imrc_opens = 0, imrc_misses = 0;   // this drive: commands that opened, and ones where the plates didn't follow
   // "alert test" from the phone: show every alert for a few seconds
  // Upshifts made during the last full-throttle pull (short-shift report)
  int ps_n = 0;
  int ps_from[4] = {0, 0, 0, 0};
  float ps_rpm[4] = {0, 0, 0, 0}, ps_target[4] = {0, 0, 0, 0};
  int ps_short = 0;                // how many of them were short shifts
  int pull_count = 0;
  float pull_rpm_lo = NAN, pull_rpm_hi = NAN, pull_afr_rich = NAN, pull_afr_lean = NAN;
  float pull_spk_lo = NAN, pull_spk_hi = NAN, pull_iat_hi = NAN, pull_oil_lo = NAN, pull_secs = 0;
  float pull_fp_lo = NAN, pull_fp_hi = NAN;   // fuel pressure range during the pull
};
// Red warnings (full screen + alarm): lean at WOT, low oil, coolant over 230 F.
// Amber cautions (banner): the rest.
enum : uint16_t { AL_LEAN_WOT = 1, AL_OIL_LOW = 2, AL_ECT_HOT = 4, AL_VOLT = 8,
                  AL_ECT_WARM = 16,    // coolant 220-230 F
                  AL_LEAN_PART = 32,   // wideband lean under part-throttle load
                  AL_TRIM_LEAN = 64,   // fuel trims maxed out lean (works without the wideband)
                  AL_IAT_HOT = 128,    // intake air over 150 F (heat soak, pulls power)
                  AL_FUEL_LOW = 256,   // under 2.5 gal or 35 miles left
                  AL_WB_DEAD = 512,    // wideband signal stuck at a rail
                  AL_FP_DROP = 1024,   // fuel pressure fell over 5 psi during a full-throttle pull (pump or feed can't keep up)
                  AL_IMRC = 2048,      // IMRC plates not following the PCM's open/close command
                  AL_OIL_DUE = 4096,   // oil change due (miles since the last change >= the interval)
                  AL_MISFIRE = 8192 }; // the PCM counted 10 or more misfires on one cylinder in the last minute or two
constexpr uint16_t AL_RED = AL_LEAN_WOT | AL_OIL_LOW | AL_ECT_HOT | AL_FP_DROP;
extern Live live;

// Module entry points
// OBD (obd.cpp)
void obd_begin();   void obd_loop();
String obd_dtc(bool clear);              // start a code read / clear, returns the first reply for the phone
String obd_mode_text(); int obd_mode();  // "poll 25/s" ; 0 = polling (streaming was removed in v2)
String obd_status();                     // one line: adapter, baud, PCM answers, last error
void obd_rescan();                       // find and set up the adapter again
void obd_pause(bool off);                // "obd off": no traffic at all (bench / passthrough tests)
String obd_raw(const String& cmd, uint16_t timeout_ms = 3000);   // one command, blocking, read-only commands only
void obd_dump(int n);                    // print the last n exchanges (command, reply, hex, result, ms)
bool obd_test(const String& which);      // built-in self-test: "board" or "car" (prints PASS / FAIL lines)
bool qh_fresh();                         // QuarterHorse samples are flowing (it then gives rpm / mph)
// Wideband volts read from the PCM (OBD or QH)
void wb_from_pcm(float volts, int src);
// Clock from the phone (main.cpp)
void clock_set(uint32_t unix_s, int tz_min); bool clock_ok(); time_t clock_now();
// USB host + QuarterHorse (usbhost.cpp)
void qh_begin();    void qh_loop();   String qh_status(); bool qh_logging(); String qh_cmd(const String& c); String qh_mark();
String usb_report();                     // everything the USB host has seen since power-up
uint32_t usb_diag_opt(); void usb_diag_set(uint32_t v); String usb_regs();   // USB jack test options + register dump (v2.2)
// USB OBD adapter (the OBDLink EX, FTDI FT-X 0403:6015) on the USB-A jack. When one is plugged in, obd.cpp talks
// to the PCM through it instead of the OBD board on Serial1.
bool usb_obd_ready();                         // plugged in and set up
int  usb_obd_read(uint8_t* b, int max);       // bytes from the adapter, never waits
int  usb_obd_write(const uint8_t* b, int n);  // queue bytes for the adapter, returns how many were taken
bool usb_obd_tx_idle();                       // everything queued has gone out
bool usb_obd_baud(uint32_t baud);             // set the adapter link's baud rate, waits until done (at most ~0.5 s)
String usb_obd_name();                        // product name the adapter reports
// Sensors
void analog_begin(); void analog_loop(); bool analog_ok(); bool analog2_ok();
float analog_raw(int board, int ch);     // last raw ADC pin volts (before dividers), NAN if not read
void analog_read_all(float out[2][4]);   // self-test: read all 8 inputs now (blocking)
void imu_begin();   void imu_loop();  bool imu_ok(); bool imu_ready(); String imu_zero();
bool imu_read_g(float g[3]);             // self-test: one raw reading in g
// Features
void calc_begin();  void calc_loop();
void log_begin();   void log_loop();  void log_shift(bool up);
void perf_begin();  void perf_loop();  void log_run();  void perf_arm();
void log_pull();
void buzzer_loop();
float shift_target(int from_gear);       // best full-throttle upshift RPM out of this gear
// Phone link (ble.cpp) and commands (commands.cpp)
void ble_begin();   void ble_loop();  void ble_evt(const String& s);
String ble_status(); bool ble_page_on();
void cmd_handle(String cmd, bool from_phone);   // every phone button and typed command
// Console + self-tests (console.cpp)
void console_loop();
void test_say(const String& s);          // one self-test line: serial, and the phone when it asked
void test_to_phone(bool on);             // self-test lines also go to the phone (obd: lines) while on
bool test_bench();
// No GPS board and no clutch switch are fitted: kept as stubs so the feature code stays unchanged.
inline bool gps_ok() { return false; }
inline bool gps_good() { return false; }

// Settings stored in flash (Preferences)
struct Settings {
  float fuel_v_empty = NAN, fuel_v_full = NAN;  // sender volts at empty / full (learned from two "fuel now" readings)
  float fp_v = NAN, fp_f = NAN;                  // last "fuel now" point: sender volts and tank fraction
  float wb_slope = 0.1621f, wb_offset = 0.4990f; // lambda = slope * V + offset (AEM X-Series, from the owner's ADX)
  float mpg_correction = 1.0f;                   // updated at each fill-up
  float tank_gal_at_fill = TANK_GALLONS;
  float gal_used_since_fill = 0;
  float tire_revs_mile = DEFAULT_TIRE_REVS_PER_MILE;
  float miles_since_fill = 0;
  // Odometer and oil change. The box counts miles from PCM speed; the owner sets it to the dash odometer once.
  double odo_mi = 0;                             // box odometer, miles
  double oil_at_mi = 0;                          // odometer reading at the last oil change
  float oil_interval_mi = 2000;                  // miles between oil changes (set from the phone)
  bool odo_set = false;                          // the odometer has been set to the dash reading
  float last_price = NAN;                        // $/gal from the last fill-up
  float mpg_avg = NAN;                           // long-run average from pump fill-ups
  int fill_count = 0;
  int tune_slot = 0;                             // F3 dial position, set from the phone
  float oil_v0 = 0.5f, oil_k = OIL_K_DEFAULT;            // oil sender: volts at 0 psi, psi per volt (fit from 'oil cal <gauge psi>')
  float oil_cv = NAN, oil_cp = NAN;               // last calibration point (volts, psi)
  float oil_div = 1.0f;                          // oil input divider: 1 = wired straight to the ADC, 2 = 100k/100k
  bool obd_stream = false;                       // v1 streaming switch: kept so saved settings load, not used in v2 (the PCM ignored streaming)
  bool obd_safe = false;                         // true: 9600 baud polling only (no fast link, no streaming)
  bool wb_tap = false;                           // wideband wire tapped into the box ADC (default no: PCM register 0x1A4)
  uint32_t passkey = 196196;                     // Bluetooth pairing passkey: change before install
};
extern Settings settings;
void settings_load(); void settings_save();
String calc_fill_up(float gallons_added, float price, uint32_t unix_time);  // returns a status line

// Log files on the microSD card
String log_list();                       // "name,bytes;name,bytes;..."
bool log_open_read(const String& name);  // start a download
int  log_read_chunk(uint8_t* buf, int max);  // 0 = finished
bool log_delete(const String& name);
String log_current_name();
bool log_sd_ok();
bool log_card_lock(uint32_t ms); void log_card_unlock();   // hold the card (its own task writes the logs)
String log_card_status();                // "ok (slowest write N ms, N rows lost)" or "MISSING (drive log off)"
bool analog_ok();
bool analog2_ok();
String status_line();                    // one-line health summary (boot, every 10 s on serial, phone "status")
String log_clip_start();                 // Start log button: returns file name
String log_clip_stop();                  // End log button: returns file name
float log_clip_secs();
void log_fill(uint32_t unix_time, float gal, float price, float miles, float mpg_pump, float mpg_box);
String log_fill_rows(int max_rows);
// Fuel sender volts from the drive logs on the card: average of the first good log and of the end of the newest one.
bool log_fuel_scan(float& v_first, String& n_first, float& v_last, String& n_last, String& note);      // newest last, one row per line: unix,gal,price,miles,mpg,box_mpg
