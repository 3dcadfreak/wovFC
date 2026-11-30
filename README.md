<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wovFC_logo_dark.svg">
  <img src="docs/img/wovFC_logo.svg" alt="wovFC" width="320">
</picture></p>

<p align="center"><b>Attitude control for multicopters, airplanes and VTOLs, with a web configurator, SD flight log and flight report.</b><br>
<a href="README.de.md">Deutsch</a> · <a href="CHANGELOG.md">Changelog</a> · License: <a href="LICENSE">GPL-3.0-or-later</a></p>

---

wovFC is a home-built flight controller firmware. It is **not an autopilot**: it controls the attitude of the
vehicle and helps in difficult flight situations, while the pilot stays in charge. A VTOL transition can be
corrected with the sticks at any time, and flying in a partly tilted state is allowed.

Its special feature: the IMU can be mounted at any angle and can be **tilted virtually in flight**. This is what
makes tailsitters and other VTOL layouts possible that ArduPilot or iNav do not support out of the box.

> ⚠️ **Experimental software. Use at your own risk.** Always remove the propellers for bench tests, motor tests and
> ESC calibration. There is no warranty of any kind (see [LICENSE](LICENSE)).

## Try it online

No hardware needed: the configurator runs in demo mode with simulated data, right in the browser.

- **[Open the configurator in demo mode](http://www.wov.at/wovFC/?demo)** – all tabs, live view, OSD editor, parameters
- **[Download a real flight log](http://www.wov.at/wovFC/wovFC_log00063.bin)** (Goblin130, bicopter tailsitter, 4 min with
  14 transitions) – open it in the tab **Logs** → *Open file …* for the 3D replay and charts, or in the
  [Overlay Studio](http://www.wov.at/wovFC/overlay-studio/?lang=en) for a video overlay
- **[Open the Overlay Studio](http://www.wov.at/wovFC/overlay-studio/?lang=en)** – load the flight log, arrange the boxes and export a green-screen MP4 (Chrome, Edge, Safari 16.4+)

## Screenshots

<p align="center"><img src="docs/img/video.jpg" alt="Flight video with overlay from Overlay Studio (Goblin130, bicopter tailsitter)" width="100%"></p>
<p align="center"><i>Flight video with overlay from Overlay Studio (Goblin130, bicopter tailsitter)</i></p>

<p align="center"><img src="docs/img/logview.jpg" alt="Log viewer with 3D replay and charts" width="100%"></p>
<p align="center"><i>Log viewer with 3D replay and charts</i></p>

| Live view | OSD editor |
|---|---|
| <img src="docs/img/live.jpg" alt="Live view"> | <img src="docs/img/osd.jpg" alt="OSD editor"> |

| Overlay Studio | Firmware update over WiFi |
|---|---|
| <img src="docs/img/overlay-studio.jpg" alt="Overlay Studio"> | <img src="docs/img/firmware.jpg" alt="Firmware update over WiFi"> |

| Flight report (PDF, generated on the vehicle) | | |
|---|---|---|
| <img src="docs/img/flight-report-1.jpg" alt="Flight report (PDF, generated on the vehicle) 1"> | <img src="docs/img/flight-report-2.jpg" alt="Flight report (PDF, generated on the vehicle) 2"> | <img src="docs/img/flight-report-3.jpg" alt="Flight report (PDF, generated on the vehicle) 3"> |

## Features

- **Mixers:** Quad X, bicopter tailsitter, quad plane VTOL (airplane + Quad X, also V-tail), custom table mixer;
  hover and forward flight mixers blended during the transition (transition by switch or pot on the radio)
- **Control:** angle and rate mode, Air Mode, feedforward, separate rates / trims / PID set for forward flight,
  thrust vectoring for yaw in forward flight
- **Filters:** gyro and D-term low pass, notch filters, dynamic notch, gyro spectrum analysis
- **Receiver:** ELRS via CRSF (with telemetry to the radio) or SBUS
- **ESC protocols:** PWM, OneShot125, DShot300, DShot600; up to 5 motors and 4 servos
- **GPS:** u-blox (UBX, NMEA fallback), home, distance, speed
- **FPV OSD:** MSP DisplayPort (DJI with wtfos msp-osd, HDZero, Walksnail), Betaflight or ArduPilot font,
  HD 50 × 18 or FHD 60 × 22, drag-and-drop OSD editor, artificial horizon, flight statistics page
- **Flight log:** ArduPilot DataFlash format (`.bin`) on microSD, readable by common log tools
- **Flight report:** PDF generated on the vehicle after each flight (settings, statistics, spectra, PID analysis)
- **Web configurator:** one HTML page, German and English; over WiFi (phone, iPad) or USB (Chrome / Edge with
  Web Serial); built-in log viewer; firmware update over WiFi for both controllers
- **Battery voltage** via voltage divider, transition statistics, flight statistics

## Hardware

Two hardware variants are supported by **the same sketches** (since v0.41):

| | Variant A: Teensy + ESP32 | Variant B: 2 × ESP32 |
|---|---|---|
| Flight controller | Teensy 4.0 | ESP32 #1: Waveshare ESP32-S3-Zero |
| Bridge (WiFi, SD, report) | Waveshare ESP32-S3-Zero | ESP32 #2: Waveshare ESP32-S3-Zero |
| Link | 2 UARTs | SPI, 8 MHz |
| FPV OSD drawn by | Teensy (Serial7) | ESP32 #2 |
| Carrier board | wovFC carrier board v2.4 | wovFC carrier board v1.0 |
| Wiring | [PDF](docs/wiring/wovFC_Wiring_Teensy_ESP32.pdf) ([German](docs/wiring/wovFC_Verkabelung_Teensy_ESP32.pdf)) | [PDF](docs/wiring/wovFC_Wiring_v1.0_ESP32x2.pdf) ([German](docs/wiring/wovFC_Verkabelung_v1.0_ESP32x2.pdf)) |

Common parts: MPU6050 IMU (GY-521, I2C), ELRS receiver (CRSF or SBUS), Adafruit 4682 microSD breakout,
optional u-blox GPS, optional voltage divider for the battery voltage, 5 V BEC. The ESP32 bridge is supplied from
the BEC through a Schottky diode (e.g. 1N5819).

Full pin assignments are in the header of [`wovFC42_FC.ino`](firmware/wovFC42_FC/wovFC42_FC.ino) and
[`wovFC42_Bridge.ino`](firmware/wovFC42_Bridge/wovFC42_Bridge.ino).

## Repository layout

```
firmware/wovFC42_FC/        flight controller sketch (Teensy 4.0 or ESP32 #1)
firmware/wovFC42_Bridge/    bridge sketch (ESP32-S3-Zero): WiFi, configurator, SD log, PDF report, OTA, OSD (variant B)
configurator/index.html     web configurator incl. log viewer (also embedded gzip-compressed in the bridge sketch)
tools/overlay-studio/       turns a flight log into a green-screen video overlay (MP4) for video editing
docs/wiring/                wiring sheets for both variants (PDF, English and German)
```

## Getting started

No external libraries are needed for either sketch.

### 1. Flight controller: `firmware/wovFC42_FC`

The board you select decides the hardware variant automatically.

- **Teensy 4.0:** install Teensyduino. Board `Teensy 4.0`, CPU Speed `600 MHz`, USB Type `Serial`.
- **ESP32 #1:** Boards Manager `esp32 by Espressif Systems` version 3.x. Board `Waveshare ESP32-S3-Zero`,
  USB CDC On Boot `Enabled`. Use a partition scheme with OTA if you want firmware updates over WiFi
  (e.g. the same as for the bridge).

### 2. Bridge: `firmware/wovFC42_Bridge`

1. Set the hardware variant at the top of the sketch: `#define WOVFC_LINK_SPI 1` for variant B (2 × ESP32),
   `0` for variant A (Teensy).
2. Boards Manager `esp32 by Espressif Systems` 3.x, Board `Waveshare ESP32-S3-Zero`, USB CDC On Boot `Enabled`,
   PSRAM `Enabled`, Partition Scheme `Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)`.
3. The first upload after changing the partition scheme must be done over USB. After that both controllers can
   be updated over WiFi from the configurator.

### 3. Connect

- **WiFi:** power up, wait about 5 s, join the network **`wovFC`** (default password **`wovFC123`**, change
  `AP_PASS` in the bridge sketch if you like) and open <http://wovfc.local> or <http://192.168.4.1>.
  On iPhone / iPad switch off mobile data if the page does not load.
- **USB:** open `configurator/index.html` in Chrome or Edge on a laptop and connect via Web Serial.

WiFi starts only after the flight controller allows it and can be switched off automatically when arming
(parameter `wifi_armoff`), because ELRS also uses 2.4 GHz. The configurator is locked while the vehicle is armed.

### Default channel map (AETR)

1 roll · 2 pitch · 3 throttle · 4 yaw · 5 arm (high = armed) · 6 mode (low = angle, high = rate) ·
7 transition (VTOL, selectable with `transition_ch`) · 8 OSD on/off (`osd_ch`)

### Serial commands

Commands work over USB or through the bridge, one line each: `help`, `dump`, `get`, `set`, `save`, `defaults`,
`calib`, `level`, `status`, `mtest`, `stest`, `esccal`, `gps`, `gpstest`, `stats`, `ver` and more. The full list is
in the header of the flight controller sketch.

## Overlay Studio

[`tools/overlay-studio/index.html`](tools/overlay-studio/index.html) runs entirely in the browser (Chrome, Edge,
Safari 16.4+), also [online](http://www.wov.at/wovFC/overlay-studio/?lang=en). Drop a wovFC `.bin` log in, choose the boxes (artificial horizon, tilt/transition, speed, altitude,
power, sticks, GPS track …), arrange them, and export an H.264 MP4 on green background to lay over your flight
video. The user interface is available in English and German.

## Development

- Version numbers are shared by both sketches and the configurator (`wovFC42_FC` ↔ `wovFC42_Bridge`).
- The configurator page is stored twice: as `configurator/index.html` and gzip-compressed in the array `PAGE_GZ`
  of the bridge sketch. Every change to the page must be applied to both.
- Code comments and all texts of the firmware are in English (since v0.42). The configurator and the flight report
  are bilingual (German / English), selected by the parameter `lang`; with German the configurator translates the
  messages of the firmware. OSD texts are always English.

## License

Copyright © 2026 Wolfgang "WOV" Vogel.

wovFC is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
later version. It is distributed WITHOUT ANY WARRANTY. See [LICENSE](LICENSE).

The wov / wovFC logo is the author's own mark.
