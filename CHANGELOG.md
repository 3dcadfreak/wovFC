# Changelog

Full details for every version are in the header of [`wovFC43_FC.ino`](firmware/wovFC43_FC/wovFC43_FC.ino)
and [`wovFC43_Bridge.ino`](firmware/wovFC43_Bridge/wovFC43_Bridge.ino).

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
