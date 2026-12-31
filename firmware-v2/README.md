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

## OBD adapter on the USB jack (added Dec 19)

Tests 1 and 2 on Dec 19 showed the car, the PCM, the box's requests, the OBD cable and the DB9 wiring are all fine,
and the SparkFun OBD board's bus side is dead. The owner's OBDLink EX (STN2232 behind an FTDI FT-X, USB 0403:6015)
read the PCM perfectly in Test 1, so it replaces the board: it sits in the car's OBD port and its USB goes into the
box's USB-A jack.

- usbhost.cpp: an FTDI device with PID 6015 (or "OBD" in its name) is treated as an OBD adapter, not a QuarterHorse.
  For it the box is only a USB serial cable (8N1, 1 ms latency, DTR/RTS on, baud chosen by obd.cpp). Nothing
  QuarterHorse-related is sent to it. The FTDI baud divisor now follows libftdi (v1 treated the FT-X as an H chip).
- obd.cpp: same commands and polling on both links. A USB adapter is used whenever one is plugged in; unplug it and
  the box goes back to the OBD board. Rate search on USB: 115200, 38400, 9600, 57600, 230400, 500000, 19200.
  "test board" on the USB adapter runs the car test instead (the adapter is powered by the car's OBD port).
- Simulation scenarios 13-16 cover the USB link (power-up, a 38400 factory rate, plugging in and out mid-drive,
  car off). The USB jack itself has never shown a device on the real box: the first boot after flashing prints
  "USB: device 0403:6015 plugged in" if the jack's wiring is right.

## v2.1 (Dec 19, evening)

- Messages the box sends while no phone page is reading (at start-up: which OBD adapter it found, USB devices
  plugged in) are kept (last 8) and sent once the page starts reading, marked "(N s ago, before the app
  connected)". Before this they were lost, because the box finds its adapter about 1.5 s after power-up and
  the phone connects 5 to 40 s later.
- USB jack read failures (the USB library's own "Bad transfer status", "Root port reset failed", "Stage
  failed" log lines) are counted and reported to the phone: "USB: something is plugged into the jack, but the
  box can't read it (N failed reads) ...", first time and then at most every 30 s.

## v2.2 (Dec 19, night): USB jack diagnostics

Every device on the jack (OBDLink, a thumb drive) attaches, then every first read fails ("HUB: Bad transfer
status 1: CHECK_SHORT_DEV_DESC" = no answer or CRC errors). The same wires work with the ESP32 as a USB device
(the laptop saw the ESP32's own USB through the jack) and the jack has 5.12 V from the regulator, so the fault is
in host mode only. v2.2 adds, on the serial port (and from the phone):

- `usb regs`: the ESP32's USB pin, PHY and host-port registers (RTC USB pad overrides, USB_WRAP PHY setup,
  USB-Serial-JTAG pad setup, IO_MUX for GPIO19/20, the host controller's mode inputs, and HPRT: connected,
  enabled, detected speed and the D+/D- line levels). Printed by itself at start-up and on the first failed read
  (and once more 10 s later).
- `usb opt N`: test options, saved, then the box restarts. Add up: 1 start the USB host before Bluetooth,
  4 PHY sends on the other clock edge, 8 swap D+/D- inside the ESP32, 16 clear the
  RTC-level USB pad overrides, 32 switch off the USB-Serial-JTAG pull-up and pad first. `usb opt 0` = normal.
  The box behaves exactly like v2.1 with options 0.

Dec 19 results (thumb drive in the jack, laptop on the box): no option helped; HPRT read the drive as LOW speed
(D+ 0, D- 1). Cause found on the laptop: this ESP32 board has an onboard WCH CH334 USB hub (1A86:8091) behind its
single USB-C, and GPIO19/20 are wired to one of its downstream ports, so the jack is in parallel with the hub port
(Windows logged "Device Descriptor Request Failed" under that hub). The first v2.2 build's "no Bluetooth" option
(2) crash-looped in NimBLE at boot; it is removed in v2.2b, and the options now live under NVS key "opt2" so the
value 3 that build saved is ignored.

## v2.3 (Dec 21): messages that match how the box is built now

Dec 20 results: the jack's D- had been on a ground pin (fixed), the first screw-terminal jack was bad inside
(replaced), and then the last fault: the DevKit's CH334 hub on GPIO19/20 spoils the jack's data lines unless the
board's USB-C has power. A power-only lead (5 V and ground, no data wires) from the box's 5 V rail into that USB-C
fixes it: PCM 30 readings a second, car test 14 of 14. The laptop in that USB-C powers the hub too, but Windows then
grabs the jack's device through the hub and the two hosts keep knocking it off. The SparkFun OBD board is out.

- "can't read it" now says the likely cause first: no power on the ESP32's USB-C (the power lead).
- New: if the device on the jack drops off and comes back 4 or more times in 20 s, the phone is told the laptop
  is probably in the ESP32's USB-C (at most once a minute).
- No adapter found: the phone is told to plug the OBDLink into the USB-A jack and check the USB-C power lead,
  instead of the old OBD board text. The box still looks for a serial OBD board on GPIO17/18.
- The car test's "no adapter" fail says the same.

## v2.4 (Dec 22): the SD card can no longer slow the PCM readings

Dec 22 report: 30 readings a second fell to 1 after a few minutes of driving, with only "PCM answering, 1 readings a
second" in the list. The simulator gives exactly that when every pass of the main loop is held up 600-900 ms while the
adapter answers normally; lost replies on the USB side look different ("adapter stopped answering ATI"). The one part of
the loop that waits that long is a drive-log write to an SD card that has stopped answering (300-500 ms each, several per
pass, never given up). The card had already gone missing on earlier boots. Not yet proven on the car.

- Logs are written by their own task from a 64 KB queue; the main loop never waits for the card. A card that stops
  answering is let go, the phone is told, and the box looks for it again every 30 s.
- Loose sensor (Qwiic) cable: three slow passes in a row and the sensors are left alone for 3 s, then the bus restarts.
- The main loop times each part. The slowest one is in Box status, and the phone is told when one keeps holding it up.
- "PCM readings are slow" says how many answers and timeouts there were, so a slow box and a slow adapter look different.
- `test/sim/run.sh` also runs the real logger against a card that dies mid-drive and comes back.

## v2.5: knock counters and fuel loop in the drive logs

Includes everything in v2.4. Three columns added at the end of every drive / log CSV: knock_all and knock_ctl (PCM RAM 0x13FC / 0x13FD, 8-bit, they
wrap; empty when the bin does not have them), and loop (OBD PID 03: 1 = closed loop, 0 = open loop). In open loop this PCM
reports its planned enrichment as fuel trim, so the report needs loop to tell the two apart. The log report (analyzer.js) reads them. Not flashed yet.

Engine health, same version: every 10 s, between 500 and 2,600 rpm and never at full throttle, the box reads the PCM's
own misfire counters (RAM 0x1508 to 0x1517, one 16-bit word per cylinder, and 0x1500 = firings checked) and adds them up
since power-on. 10 or more on one cylinder in the last minute or two raises the amber misfire alert (8192). The IMRC
fault timer (0x1684, 1/8 s steps, fault at 5 s) joined the 3 s memory batch. All reads, nothing is written.

## v2.6 (Dec 22): the SD card is optional

Includes everything in v2.5. With no card, or a card that has stopped answering, the phone is told once: "... so the
drive log isn't available. PCM readings still work". Everything that isn't a log runs as normal.

- Only the card's own task looks for a card, also at start-up, so neither the start nor the main loop waits for one.
- A card that cuts out 3 times is left alone until the next start. Start log makes the box look again right away.
- With no card the log list, Start log, fill-up list and "fuel from logs" answer right away instead of waiting.
- `test bench` no longer fails without a card.
- Needs a card: drive logs, Start log files, the shift / run / pull / fill-up lists, QuarterHorse logs. Mileage, MPG and
  calibration don't (they are kept in the ESP32).
- `test/sim/run.sh` also starts the logger with no card in, and with a card that keeps cutting out.

## v2.7 (Dec 22): the right gear, from RPM and speed

Includes everything in v2.6. The gear on the phone was N or late much of the time in 1st and 2nd, in hard pulls and after
shifts. Cause: the PCM smooths its speed, so it runs about 3/4 of a second behind RPM, and the box divided one by the other.

- `gear.cpp` now follows the car's real speed for each gear at the same time, puts it through the PCM's delay, and picks the
  gear that fits both readings. No clutch or gear switch needed.
- The gear stays up during a shift instead of dropping to N. Rolling to a stop out of gear shows N within about 1 to 2 s
  instead of counting down 3-2-1. Pulling away shows 1 while the clutch still slips.
- Shift lists: v2.6 caught 72 of 249 upshifts in the logs and made up 173 shifts, most of them downshifts from coasting. v2.7
  catches 230 and makes up 25. Downshifts only count when RPM is over 1,500 at the match, so it lists 7 of 26 (v2.6: 12). Shift RPM is typically 50 low instead of 200. At 9 RPM readings a second a rev-match score is still rough.
- Tire size starts at 805 revs per mile (measured), is learned only from steady cruising and can't wander more than 5%.
- The gear column in the drive logs is the gear engaged at that moment (0 with the clutch in); the phone gets the held one.

Checked with 16 recorded drives (2.3 hours) cut down to the box's reading rate, against gears worked out from the full
recordings with the delay taken out (there is no gear sensor, and about 15% of the time that was too unclear to score):
in gear, the display was right 97% of the time, v2.6 64%. At only 1 reading a second it is right 78%, v2.6 56%: too few
readings can't be fixed here. The settings were picked on the same drives, so expect a little less on new ones.
`test/sim/run.sh` runs a made-up drive through the real code; `gsim <file>...` runs recorded ones. Not run on the car yet.

## v2.8 (Dec 31): never run ahead of the phone

On a drive the app started showing old readings after about 10 minutes, and still did after a restart of the car. The box sends about
35 messages a second. Before page v49 the page redrew itself for every one of them; once a phone can't keep up (heat is the likely
reason), the messages wait in line inside the phone and the readings fall further and further behind. Not proven on the real phone.

- Page v49 reads every message but draws only the newest of each kind, less often when drawing is slow. The sideways cluster draws its
  fixed parts once instead of 30 times a second. It measures how far behind it is, shows it at the top ("3 s behind") and in the ⚠ list.
- G frames carry a number (`"s"`), and page v49 answers `hi <number>` about 4 times a second. With more than 12 unread (0.6 s) the box
  waits. If the answers stop it sends 2 a second, so it can't get stuck. Pages before v49 only say `hi` and work as before.
- With firmware before 2.8, page v49 stops saying `hi` for a few seconds when it is over 2 s behind; the box then slows down by itself.
- Frame A has `"t"`, milliseconds since start. `status` shows how long the box has waited for the phone.

Test: `node test/slow-phone/slow.js . 28 1 40 20` (needs Playwright): a browser that needs 40 ms per message.
