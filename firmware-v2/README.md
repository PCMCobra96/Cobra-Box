# Cobra Box firmware v2 (Dec 19 2026)

Rewritten from scratch after the Dec 18 OBD "BUS ERROR" trouble. v1 stays in `firmware/` for going back.

What is new (hardware side, all new code):
- **OBD (obd.cpp)**: one request at a time, every exchange kept in a log of the last 160 (command, raw reply text + hex,
  how long, result). Every answer is sorted: OK, NO DATA, BUS ERROR, FB ERROR, DATA ERROR, BUS BUSY, ?, TIMEOUT,
  ADAPTER RESTARTED. No reset loops: while the PCM is silent the box slows to about 1 request a second and checks the
  adapter with ATI every 10 s. A late answer is thrown away instead of being read as the next one. Read-only:
  mode 01, 03, 04 (phone, engine off) and 23 only. Rapid-packet streaming removed (the PCM never sent packets).
- **USB host (usbhost.cpp)**: logs the host start, every device plugged in (IDs, name, speed) and unplugs. Any USB
  device is reported, so a mouse in the jack proves the jack's 5 V and data wires. QuarterHorse logging as in v1.
- **Sensors**: ADC boards and the G sensor are looked for again every 5 s (a loose Qwiic cable pushed back in is found
  without a restart). Raw pin volts kept for the self-test.
- **Console (console.cpp)**: type `help` at 115200 baud on COM6. Self-tests print PASS / FAIL with the exact bytes:
  - `test bench`: I2C, both ADCs, G sensor, SD write/read, USB jack, Bluetooth (laptop power is enough)
  - `test board`: OBD board check with the OBD cable OUT of the car, box powered from the car (healthy = NO DATA)
  - `test car`: OBD cable IN the car, key on / engine running (expects 41 00, RPM, speed, PCM RAM reads)
  - `obd log [n]`, `obd raw <cmd>`, `obd status`, `obd off|on`, `usb`, `status`
- Drive logs are only created once the PCM answers (no more header-only files from bench power-ups).

Kept as they were (reviewed, not rewritten): the Bluetooth service, pairing, frames and replies (the page, app v36,
works unchanged), every phone command, the saved settings (same NVS keys), fuel / mpg / odometer / oil, timers,
shift and launch scores, alerts, IMRC, G meter, QuarterHorse log format.

Removed: body relays, fan / A/C / clutch wire inputs, GPS board (none are fitted; fans and A/C come from the PCM).

Tested so far: compiles for the ESP32-S3 (cloud compile check, every file), and `test/sim/run.sh` runs the real
obd.cpp against a simulated adapter + PCM (healthy car, box restart with the adapter at 115200, BUS ERROR on every
request, key off then on, unpowered board, adapter restart, a late answer, the three self-tests' OBD parts, code read,
raw command filter): all pass. Not yet run on the real box.

Flash (laptop): download the repo zip, back up `C:\Claude\cobra-box\firmware\src` and `platformio.ini`, copy
`firmware-v2/src` and `firmware-v2/platformio.ini` in, `python -m platformio run -t upload --upload-port COM6`.
