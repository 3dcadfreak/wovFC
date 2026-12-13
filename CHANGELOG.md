# Changelog

Full details for every version are in the header of [`wovFC45_FC.ino`](firmware/wovFC45_FC/wovFC45_FC.ino)
and [`wovFC45_Bridge.ino`](firmware/wovFC45_Bridge/wovFC45_Bridge.ino).

## v0.46.0 – one hardware: two ESP32 S3 Zero
- Sketch folders renamed for the main version 0.46: `wovFC46_FC`, `wovFC46_Bridge`, `wovFC46_Ground`.
- Overlay Studio (`tools/overlay-studio/`): the preview always fits into the window (very wide windows cut it off before).
- Hardware: photos of the carrier board v1.0 and the housing (`docs/img/hardware/`), 3D-printable housing with
  logo inlays for a multi-colour print (`hardware/housing/`), new section in the README.
- **Teensy 4.0 variant removed.** wovFC runs on two ESP32 S3 Zero on the carrier board v1.0. The last version with
  Teensy support is v0.45.13; the last published one on GitHub is v0.43 (tag `v0.43`). FC: the `WOVFC_TEENSY` code paths are gone (about 1,100 lines); the
  compiled ESP32 firmware is unchanged by this. Bridge: no UART variant (`WOVFC_LINK_SPI` removed), no `.hex`
  update. Configurator: no Teensy texts, pins and `.hex` check. GitHub Actions builds `…_FC.bin`, `…_Bridge.bin`
  and the two ground stations.
- **Analog current sensor (Pololu ACS72981) removed.** Current sensor = Matek I2C-INA-BM (`cur_en` 2) or none;
  battery voltage from the voltage divider or from the Matek. Parameters `cur_scale`, `cur_offset` and the command
  `curcal` are gone; GPIO2 of ESP32 #1 is free. A stored `cur_en` = 1 now counts as "off".
- EEPROM: the stored parameters are taken over automatically (layout version 4, the two removed parameters are
  skipped). Flight code otherwise unchanged.

## v0.45.13 – tricopter: thrust and pitch share of the rear motor
- FC: new parameters `tri_rear_thr` (thrust weight of M3, default 1.0) and `tri_rear_pitch` (factor on the pitch
  weight of M3, default 1.0) for the tricopter layouts 3 and 4, e.g. for a VTOL with the front motors close to the CG
  (Wombat: 2 × 87 mm / 333 mm = 0.52). Defaults keep the previous behaviour.
- Configurator: both parameters in Flight Control → HOVER → Layout, visible only with a tricopter layout.

## v0.45.12 – live data for the cockpit screen of wovPhone
- FC: after the command `gslive` (no reply) it sends the line `GL` 4 times per second for 3 s – also while armed:
  battery voltage and cells, warning, current, mAh, remaining charge, receiver protocol and link (LQ, RSSI), GPS
  fix and satellites, OSD state, angle / rate mode, transition position, VTOL, armed and channels 1..8.
- Bridge passes GL on (BLE and ESP-NOW). Ground station: version number only.

## v0.45.11 – GPS position on the screens "GPS"
- FC: the GT line carries the position (latitude, longitude in 1e-7 degrees; 0, 0 without a 2D / 3D fix) as fields
  25 and 26. Older readers take only the first 24 fields.
- Ground station (and web emulator): screen "GPS" with the assessment ("GPS bereit") and the position line
  ("39.32847° N  9.14594° O") right below the bars, then the information as in gpstest (line spacing 24 px so
  everything fits the round display). Without a fix: "Position: noch kein Fix".
- wovWatch / wovPhone: position line right below the assessment. Bridge: version number only.

## v0.45.10 – satellite positions for a sky plot
- FC: elevation and azimuth of every satellite heard (UBX NAV-SAT, NAV-SVINFO of the u-blox 6, NMEA GSV). The GV
  entries carry them as two extra fields (`<sys><id>:<cno>:<used>:<elev>:<azim>`, -99 / -1 = unknown; older readers
  ignore them), a new line `GK` lists the satellites beyond the 12 strongest. Bridge passes GK on. Used by the sky
  plot of the iPhone app wovPhone. Ground station: version number only.

## v0.45.9 – battery voltage on the ground station
- Ground station, horizon: bottom row as in wovWatch – "Armiert" (only when armed) and the battery voltage side by
  side. The voltage pill keeps the width of "88.88 V" (nothing moves when the digits change) and turns red with the
  battery warning of the FC. The value comes with the attitude packet of the bridge (since v0.45.0); without a
  measured voltage there is no pill. Web emulator: same, with a demo battery (4S, warning near the end of the demo
  flight). FC and bridge: version number only.

## v0.45.8 – fix: bridge v0.45.7 with an older FC
- An FC older than v0.45.7 does not know the line `btemp` of the bridge and answered every 2 s with
  "unknown command" (visible in the terminal). Such an answer at the start of an FC update was taken as the refusal
  of the update, so the update of the older FC kept failing. The bridge now swallows this answer, stops sending
  `btemp` to this FC until it restarts, and the update works. FC and ground station: version number only.

## v0.45.7 – temperatures
- Temperatures of the FC chip (ESP32-S3 / Teensy), the IMU (MPU6050, read anyway with the sensor data), the bridge
  chip (sent to the FC every 2 s, line `btemp`) and the I2C current sensor (die temperature, once per second).
  All are chip temperatures: the processors run warmer than the air, IMU and current sensor are close to it.
- `status`: line `Temperature: ESP32 #1 48.1 C, IMU 31.2 C, ESP32 #2 45.0 C, current sensor 29.4 C`.
- Flight log: new record **TEMP** (1 Hz): `TimeUS, IMU, FC, Bridge, Curr` in °C (NaN = not available).
- Configurator, Live: row "Temp" with the IMU temperature, all values in the tooltip (stream line `TT`, 1 Hz).
- Ground station: version number only.

## v0.45.6 – terminal with command history
- Configurator, "Log and terminal": arrow up / down brings back the last commands, as in a shell. The last 50
  commands are kept in the browser (also after reloading); a repeated command is stored once; the line being typed
  is kept while browsing. FC and ground station: version number only.

## v0.45.5 – ground station update without display chaos, one version for all parts
- **Ground station, firmware update over WiFi:** the file is first received into the PSRAM (clean progress), checked
  (ground station marker, display tag – a wrong file is refused before anything is written) and then written to the
  flash with the backlight off. While the flash is written the PSRAM cannot be read; the CrowPanel reads its picture
  from the PSRAM all the time, so the display drifted and was scrambled during the transfer. Without enough PSRAM:
  as before.
- **Ground station, Info:** the name of the bridge is asked again when the connection is up (and when Info is
  opened) and stored – a renamed bridge (wovFC44_Bridge → wovFC45_Bridge) is shown without pairing again. Versions
  without prefix (ground station "v0.45.5", FC "v0.45.5") so the lines fit the round display.
- Configurator: line "This configurator page belongs to wovFC v0.44." removed (the running versions are shown below).
- From now on FC, bridge and ground station carry the same version number (here v0.45.5, ground station before:
  v0.45.0). Web emulator adapted.

## v0.45.4 – current sensor with INA238
- The Matek I2C-INA-BM is also built with the **TI INA238** (16 bit) instead of the INA228 (20 bit); such boards
  were not found ("not found"). Now both chips are recognised by their device ID. INA238: shunt 1.25 µV per bit
  (6.25 mA with the 0.2 mΩ shunt), bus voltage 3.125 mV per bit, same configuration and parameters. The message at
  the start and `status` name the chip. Configurator hints and translations adapted.
- FC and bridge v0.45.4.

## v0.45.3 – i2cscan fixed
- `i2cscan` probes each address with a read of one byte instead of an empty write. On the ESP32 the empty write
  reported devices that do not exist and missed the MPU6050. FC and bridge v0.45.3 (bridge: version only).

## v0.45.2 – command i2cscan
- New terminal command **`i2cscan`** (disarmed): lists every device on the I2C bus, once at 400 kHz and once at
  100 kHz, with names (MPU6050 0x68 / 0x69, Matek I2C-INA-BM 0x45 / 0x44 / 0x41) and the ID registers of INA chips;
  hints if the IMU or the current sensor is missing (SDA / SCL swapped, GND, supply) or answers only slowly.
  The scan runs where the bus is read anyway (IMU task or control loop), never at the same time as the IMU.
- `status` with the I2C current sensor: address, voltage at the sensor, current, read errors since the start.
- FC and bridge v0.45.2 (bridge: version only). Ground station and wovWatch unchanged.

## v0.45.1 – I2C current sensor replaces the voltage divider
- With the I2C current sensor (`cur_en` = 2, Matek I2C-INA-BM) the **voltage divider is switched off**: no reading
  of the battery pin and no open-pin test any more, `bat_div` is not used. The battery voltage comes only from the
  sensor (measured at its battery pads; below 0.5 V = no battery).
- Status line "Battery" names the source (current sensor / voltage divider) and, without voltage, the reason:
  sensor not found, or no voltage at the sensor (battery connected to the pads of the Matek board?).
- Configurator: `bat_div` is greyed out with the I2C sensor; the tooltip of "Batt" (Live) names the sensor; the
  setup summary shows "I2C sensor" instead of the divider ratio.
- FC and bridge (configurator page) v0.45.1. Ground station and wovWatch unchanged.

## v0.45.0 – Bluetooth LE for wovWatch, new main version
- **Bluetooth LE for wovWatch** (Apple Watch app, bridge v0.23): the bridge offers the same packets as for the
  ESP-NOW ground station also in a GATT service (service `77F0C000-5747-4A1D-9C55-776F76464300`, notify
  `…C001` to the watch, write `…C002` to the bridge; one watch at a time, low TX power). Same radio rules as WiFi and
  ESP-NOW: on while the WiFi is on; in flight only if the watch asks for the horizon in flight and was heard in the
  last minute. Text lines (configuration, channels, GPS) go to every connected station in its configuration session.
  Needs the library **NimBLE-Arduino** (h2zero, 2.x); `#define WOVFC_BLE 0` builds the bridge without BLE and
  without the library. The automatic build installs it.
- Attitude packet `A` (ESP-NOW and BLE): 3 more bytes – battery voltage in 10 mV (SPI variant; 0 = unknown) and the
  battery warning of the FC. 13 instead of 10 bytes per packet; ground stations from v0.44 read only the first five.
- New main version: sketches **wovFC45_FC / wovFC45_Bridge / wovFC45_Ground**, three-part version numbers
  (v0.45.0, v0.45.1 … for small changes). Contains all of v0.44.1 .. v0.44.7. The bridge is named `wovFC45_Bridge`
  (WiFi info, BLE device name in the scan response; the watch finds it by the service).
- No change to the flight control, the parameters or the EEPROM contents.

## v0.44.7 – ground station on the Waveshare knob display
- Ground station also on the **Waveshare ESP32-S3-Knob-Touch-LCD-1.8** (360 × 360, ST77916 over QSPI, CST816 touch,
  knob with two switch contacts and without button): `#define GS_BOARD 2` at the top of the sketch (1 = CrowPanel).
  All screens are the same, drawn at 3/4 size: the screens keep their 480 × 480 layout, the drawing functions scale
  it; fonts (DejaVu Sans Bold 15.75 / 21.75 / 31.5 px) and the logo exist in both sizes. Tap = press, touch and
  hold = back. CrowPanel pictures unchanged (checked pixel by pixel in the simulation).
- WiFi update of the ground station: second marker for the display (`wovGS-BOARD-C21` / `-K18`); a firmware for the
  other display is refused. Automatic build: also `…_Ground_Knob18.bin`.
- Correction: the Arduino IDE does not read `sketch.yaml` (only `arduino-cli` does). The IDE remembers the board
  settings per sketch folder path: use a fixed work folder. READMEs and the comments in `sketch.yaml` corrected.

## v0.44.6 – ground station screen "GPS"
- Ground station: new screen **GPS** in the menu directly below "Kanäle": the 12 strongest satellites as bars
  (signal 0..50 dBHz, green = used for the fix; the knob selects one, shown in words) and below the information
  of `gpstest` live: protocol, baud rate, bytes/s, positions/s, fix, satellites used, satellites heard per system,
  best / mean signal, accuracy, GPS time and an assessment. Once per second. Also in the emulator (demo GPS).
- FC: satellite table from NAV-SAT (u-blox M8/M10), **NAV-SVINFO (u-blox 6, LEA-6H / NEO-6M)** and NMEA GSV / GSA.
  `gpstest` now also shows the satellites of u-blox 6 modules. Command `gsgps` (from the bridge, no reply): the
  lines `GV` (satellites) and `GT` (status) for 3 s, only while disarmed. The satellite messages of the module are
  switched on only while `gpstest` or this screen needs them.

## v0.44.5 – ground station: armed note
- Ground station horizon: small red note "Armiert" / "Armed" at the bottom while the FC is armed (nothing when
  disarmed). Also in the emulator.

## v0.44.4 – ground station screen "Kanäle"
- Ground station: new screen **Kanäle** (Channels) in the menu directly below "Horizont": the 16 receiver channels and
  the outputs (motors 0..100 %, servos in µs) live as bars, 10 times per second. Turning the knob selects a bar, its
  value is shown in large figures; pressing goes back. Also in the emulator (with moving demo sticks).
- Every sketch folder has a `sketch.yaml` with board, flash, PSRAM and partition scheme: `arduino-cli compile` takes
  them from there (the Arduino IDE does not read it, see v0.44.7). Ground station: partition scheme
  `16M Flash (2MB APP/12.5MB FATFS)` (also in the automatic build).
- FC: command `gsrc` (from the bridge, no reply): for 3 s the lines `GR` (receiver channels) and `GO` (outputs), only
  while disarmed. The bridge passes them to the ground station only (not into the configurator terminal).

## v0.44.3 – ground station colours
- Ground station: red and blue were swapped on the real CrowPanel display (sky orange, ground blue, menu bar brown).
  The colour pins of the display (R0..R4 / B0..B4) are now assigned the right way round.

## v0.44.2 – ground station start picture
- Ground station: after switching on, the display shows the wovFC logo on black with the version for 3 s, then the
  horizon (turning or pressing the knob or touching skips it). The radio already works meanwhile. Also in the emulator.

## v0.44.1 – OSD logo, ground station, current sensor choice
- Version numbers have three parts from now on: v0.44.1, v0.44.2 … for small changes, so every build can be told
  apart (terminal `ver`, OSD logo, configurator „Läuft jetzt“ for FC and bridge, ground station info).
- New OSD font choice `osd_font` = 2 “wovFC”: ArduPilot symbols, but the FC reports itself as `WOVF`, so wtfos /
  msp-osd loads `font_wovf_hd.png` from the SD card of the goggles. After switching on, the OSD shows the wovFC logo
  for 10 s while disarmed, with version and vehicle name (like the boot logo of iNav). The ArduPilot font stays
  untouched, so ArduPilot vehicles on the same goggles are not affected.
- Small wovFC logo as OSD element `osd_logo_pos` (3 characters 0xF5–0xF7, bottom right by default, movable and
  switchable in the OSD editor), shown in flight too – with the wovFC font only.
- Configurator, tab OSD: *Create wovFC font* turns the ArduPilot font of the goggles (`font_ardu_hd.png`) into
  `font_wovf_hd.png` with the logo in 20 characters the wovFC OSD does not use (0xD0–0xDF, 0xF0–0xF3) and the
  small logo in 0xF5–0xF7.
- OSD uses the font symbols for mAh and A (both fonts) and mW (ArduPilot / wovFC font) instead of letters.
- Bridge v0.22: the same for the OSD of variant B.
- Current sensor to choose (`cur_en`): none / analog (Pololu ACS72981 on pad 24 / GPIO2) / I2C: Matek I2C-INA-BM
  (TI INA228, on the I2C bus of the MPU6050, address found by itself, also gives the battery voltage). New parameter
  `cur_gain` (%, I2C correction); the configurator's charge comparison sets `cur_scale` or `cur_gain`.
- GPS baud rate (`gps_baud`, appended parameter): automatic search as before, or fixed 9600 … 230400 baud (no search,
  the module keeps its baud rate; UBX 10 Hz, at 9600 baud 5 Hz). Also in the ground station menu.
- GPS rate (`gps_rate`, appended parameter): Maximal (10 Hz where the baud rate allows it) or 5 Hz. Modules with
  the u-blox 6 protocol (also clones) are asked for 10 Hz from 38400 baud; the FC measures the real rate and goes
  back to 5 Hz when the module does not keep up (genuine LEA-6H / NEO-6M). Also in the ground station menu.
- GPS: u-blox 6 (LEA-6H, NEO-6M) supported – they have no NAV-PVT, the FC reads NAV-POSLLH / SOL / VELNED /
  TIMEUTC (5 Hz). Also found when the module sends UBX only (e.g. set up by ArduPilot before).
- Fix FC update over WiFi: the bridge read the block number of the acknowledgement with atol() from a line that
  was not terminated. After "FX,A,1000" the buffer still held the rest of the longer line "FX,READY,1966080", so
  block 1000 was taken as an old acknowledgement -> "FC bestätigt nicht mehr" at 100 %. Every firmware above
  512 KB (1000 blocks) failed; v0.44 is the first one that big. Lines from the FC are now terminated.
- FC update: the FC waits for the link after the final image check and sends its last lines out; after the restart
  the new firmware reports "FX,DONE"; the bridge waits up to 60 s after the last block and also takes an FC that
  answers again after the restart as success. On an abort the FC logs the last good block and what came after it,
  the bridge names the block.
- Fix GPS (also before v0.44): a position that arrived while the bytes were being read looked like "from the future";
  the age check underflowed, the FC took the module as gone, searched and configured it again and again (the same
  terminal line every second, "kein Empfänger" in the live view). Now the time is taken after reading.
- GPS: a module that already sends UBX positions is taken as it is (no new configuration), with one terminal line;
  a u-blox 6 without fix shows "kein Fix" instead of "kein Empfänger".
- Fix GPS: UBX counts as working only when position packets (NAV-PVT) arrive, not already at the acknowledgement of
  the configuration; modules that acknowledge but send no NAV-PVT now stay with NMEA.
- Fix GPS: when the module did not take the UBX configuration, the search found NMEA again but took the module as
  gone at once (old time stamp) and searched forever. Now it stays with NMEA.
- LED strip removed for all variants (Teensy pin 16, parameters `led_count` / `led_bright`). Stored parameters are
  converted once at the first start (EEPROM layout version 3); nothing has to be set again. A firmware older than
  v0.44 no longer reads the converted block (it starts with defaults).
- New defaults: `osd_res` FHD 60 × 22, `osd_font` wovFC, `bat_warn` 3.3 V, `fw_frame_type` flying wing,
  `fw_yaw_mot` 0.2, `fw_maxdeg_pitch_rate` 100, `fw_maxdeg_yaw_rate` 150, `fw_force_rate` on. Stored values stay.
- New ground station `wovFC44_Ground` for the Elecrow CrowPanel 2.1" ESP32-S3 rotary display (round 480 × 480,
  knob, touch): artificial horizon on the ground and optionally in flight; after landing flight statistics, the most
  important parameters, calibration and saving. ESP-NOW to the bridge (v0.22: station interface next to the access
  point; in flight only the attitude, without access point, if the station asks for it). The FC sends the attitude
  (line `GA`, 20 Hz) only while the bridge asks with `gs`. Firmware update of the station over its own WiFi `wovGS`
  (QR code on the display, upload page, only ground station firmware accepted).
- Ground station emulator `tools/ground-emulator/index.html` (also on GitHub Pages under `/ground/`): the station in
  the browser with demo mode (simulated bridge and FC, demo flight, link fault, WiFi update).

## v0.43 – Setup and battery
- IMU mounting detected automatically: two measurements at rest (reference attitude, front raised) give
  `imu_roll`, `imu_pitch` and `imu_yaw`; works for multicopters, airplanes and VTOLs (also lying in the forward
  flight attitude). New command `imuacc`.
- Analog current sensor (`cur_en`, `cur_scale`, `cur_offset`; command `curcal`), used mAh since plug-in,
  remaining charge from `bat_capacity`, warning below `bat_warn_pct`. Shown in the live view, OSD (new elements
  current and mAh, statistics page), CRSF telemetry, MSP, flight log (`BAT`: `Curr`, `CurrTot`, `RemPct`),
  statistics and PDF report. Correction of `cur_scale` from the charged mAh in the configurator.
- Artificial horizon redrawn like a round attitude instrument (pitch ladder every 5°, roll scale with pointer,
  aircraft symbol): live view, 3D viewer and Overlay Studio.
- Log viewer: export of the GPS track as KML (Google Earth, 3D, coloured by flight phase) and GPX.
- Configurator and Overlay Studio open a flight log from the address (`?log=…`).
- Bridge v0.21: reads the longer data block of the FC (also the old one), OSD elements and report section for the
  current sensor.
- GitHub: automatic build of all four firmware variants, compiled files attached to releases, online demo on
  GitHub Pages.

## v0.42 – English
- All texts of the flight controller are English: command replies and errors, `help`, `status`, `stats`, `gpstest`,
  ESC calibration, firmware update, arming refusals, mixer names and output labels, and the messages in the flight
  log (e.g. `Trans fwd …`, `Mode RATE`, `Date: …` instead of `Datum: …`).
- Flight report (PDF on the vehicle) in German or English, following the parameter `lang`, with the same wording as
  the PDF export of the configurator. Mixer names are shown in the language of the report.
- Bridge (v0.20): serial monitor, `/api/info` and all error replies in English.
- Configurator: with `lang 0` it shows all messages of the firmware in German (also those of the demo mode), reads
  the new `Date:` line and older German logs alike.
- Overlay Studio reads the `Date:` line of logs from v0.42 on.
- No change to the control loop, the parameters or the EEPROM contents.

## v0.41 – Merge (first public release)
- One flight control sketch (`wovFC41_FC.ino`) and one bridge sketch (`wovFC41_Bridge.ino`, bridge v0.19) for both
  hardware variants: Teensy 4.0 + ESP32-S3 bridge (UART) and 2 × ESP32-S3-Zero (SPI, carrier board v1.0).
- The flight controller variant follows from the board selected in the Arduino IDE; the bridge variant is set with
  `WOVFC_LINK_SPI`. One configurator for both.
- For the Teensy as well: configurator locked while armed, `looptime` (+ bench), CRSF telemetry counters in `info`.
- Overrun diagnosis of the control loop per section.

## v0.40
- Port to two ESP32-S3-Zero: ESP32 #1 flight control (control loop on core 1, WiFi off), ESP32 #2 WiFi,
  configurator, SD log, PDF report, firmware update and FPV OSD. SPI link at 8 MHz.

## v0.39
- OSD editor (drag and drop), selectable OSD grid (HD 50 × 18 / FHD 60 × 22), Betaflight or ArduPilot font,
  artificial horizon, flight statistics on the OSD, OSD demo, more reliable USB connection.

## v0.38
- FPV OSD with MSP DisplayPort (DJI with wtfos msp-osd, HDZero, Walksnail), OSD switch channel `osd_ch`.

## v0.37
- Quad plane VTOL (airplane with Quad X for hover, also V-tail), fifth motor output M5.

## v0.36
- Configurator and flight reports in German and English (parameter `lang`).

## v0.35
- Separate trims, rates and optional forced RATE mode for forward flight.

## v0.34
- New wov FC logo in the configurator.

## v0.33
- GPS (u-blox UBX / NMEA), more flight statistics, DShot300, ESC calibration, LED strip (Teensy).

## v0.32
- Air Mode.

## v0.31
- CRSF telemetry to the radio.

## v0.30
- Date / time and firmware update over WiFi.

## v0.29
- Battery voltage via voltage divider.

## v0.27 – v0.28
- Flight report at disarm, containing all parameters.

## v0.25 – v0.26
- Transition statistics; live stream includes the transition channel.

## v0.23 – v0.24
- Own rate PID set for forward flight; yaw in forward flight by thrust difference.

## v0.22
- VTOL transition between hover and forward flight.

## v0.21
- Flight log on SD card in ArduPilot DataFlash format (`.bin`).

## v0.15 – v0.20
- Flight statistics, gyro spectrum, PID analysis, feedforward, vehicle name, parameter list in portions.

## v0.10 – v0.14
- Betaflight motor order, extended filter chain, selectable layout (`frame_type`), servo pin order, table mixer.

## v0.2 – v0.9
- Parameters via USB and EEPROM, SBUS / CRSF, level calibration, ESP32 WiFi bridge, 4 motors + 4 servos,
  ESC protocols PWM / OneShot125 / DShot600.
