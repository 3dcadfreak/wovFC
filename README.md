<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wovFC_logo_dark.svg">
  <img src="docs/img/wovFC_logo.svg" alt="wovFC" width="320">
</picture></p>

<p align="center"><b>Attitude control for multicopters, airplanes and VTOLs, with a web configurator, SD flight log and flight report.</b><br>
<a href="README.de.md">Deutsch</a> · <a href="CHANGELOG.md">Changelog</a> · License: <a href="LICENSE">GPL-3.0-or-later</a><br>
<a href="https://github.com/3dcadfreak/wovFC/actions/workflows/build.yml"><img src="https://github.com/3dcadfreak/wovFC/actions/workflows/build.yml/badge.svg" alt="Build firmware"></a></p>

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

- **[Online demo page](https://3dcadfreak.github.io/wovFC/)** – overview with all links
- **[Flight video on YouTube](https://youtu.be/wXkVFewqWEg)** – Goblin130 with the overlay from the Overlay Studio
- **[Configurator in demo mode](https://3dcadfreak.github.io/wovFC/configurator/?demo)** – all tabs, live view, OSD editor, parameters
- **[Log viewer with a real flight](https://3dcadfreak.github.io/wovFC/configurator/?demo&log=../demo/wovFC_log00063.bin)** (Goblin130, bicopter
  tailsitter, 4 min with 14 transitions) – 3D replay and charts, the log opens by itself
  ([download the log](demo/wovFC_log00063.bin))
- **[Overlay Studio with the same flight](https://3dcadfreak.github.io/wovFC/overlay-studio/?lang=en&log=../demo/wovFC_log00063.bin)** – arrange
  the boxes and export a green-screen MP4 (Chrome, Edge, Safari 16.4+)

## Screenshots

<p align="center"><a href="https://youtu.be/wXkVFewqWEg"><img src="docs/img/video.jpg" alt="Flight video with overlay from Overlay Studio (Goblin130, bicopter tailsitter)" width="100%"></a></p>
<p align="center"><i>Flight video with overlay from Overlay Studio (Goblin130, bicopter tailsitter) – <a href="https://youtu.be/wXkVFewqWEg">▶ watch on YouTube</a></i></p>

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
- **Battery:** voltage via voltage divider; optional analog current sensor (e.g. ACS72981) with used mAh,
  remaining charge from the battery capacity and a low charge warning (OSD, telemetry, LED, flight log, report)
- **Setup help:** IMU mounting angles detected automatically from two attitudes; level calibration
- **GPS track export:** KML for Google Earth (3D, coloured by flight phase) and GPX, straight from the log viewer
- Transition statistics, flight statistics

## Hardware

Two hardware variants are supported by **the same sketches** (since v0.41):

| | Variant A: Teensy + ESP32 | Variant B: 2 × ESP32 |
|---|---|---|
| Flight controller | Teensy 4.0 | ESP32 #1: ESP32 S3 Zero |
| Bridge (WiFi, SD, report) | ESP32 S3 Zero | ESP32 #2: ESP32 S3 Zero |
| Link | 2 UARTs | SPI, 8 MHz |
| FPV OSD drawn by | Teensy (Serial7) | ESP32 #2 |
| Carrier board | wovFC carrier board v2.4 | wovFC carrier board v1.0 |
| Wiring | [PDF](docs/wiring/wovFC_Wiring_Teensy_ESP32.pdf) ([German](docs/wiring/wovFC_Verkabelung_Teensy_ESP32.pdf)) | [PDF](docs/wiring/wovFC_Wiring_v1.0_ESP32x2.pdf) ([German](docs/wiring/wovFC_Verkabelung_v1.0_ESP32x2.pdf)) |

Common parts: MPU6050 IMU (GY-521, I2C), ELRS receiver (CRSF or SBUS), Adafruit 4682 microSD breakout,
optional u-blox GPS, optional voltage divider for the battery voltage, optional analog current sensor with 3.3 V
supply (e.g. Pololu ACS72981-100U3; output to Teensy pad 24 / ESP32 GPIO2), 5 V BEC. The ESP32 bridge is supplied from
the BEC through a Schottky diode (e.g. 1N5819).

Full pin assignments are in the header of [`wovFC43_FC.ino`](firmware/wovFC43_FC/wovFC43_FC.ino) and
[`wovFC43_Bridge.ino`](firmware/wovFC43_Bridge/wovFC43_Bridge.ino).

## Repository layout

```
firmware/wovFC43_FC/        flight controller sketch (Teensy 4.0 or ESP32 #1)
firmware/wovFC43_Bridge/    bridge sketch (ESP32 S3 Zero): WiFi, configurator, SD log, PDF report, OTA, OSD (variant B)
configurator/index.html     web configurator incl. log viewer (also embedded gzip-compressed in the bridge sketch)
tools/overlay-studio/       turns a flight log into a green-screen video overlay (MP4) for video editing
docs/wiring/                wiring sheets for both variants (PDF, English and German)
docs/pages/                 landing page of the online demo (GitHub Pages)
demo/                       demo flight log for the online demo
.github/workflows/          automatic build of the firmware, publishing of the online demo
```

## Getting started

No external libraries are needed for either sketch.

**Ready-made firmware:** every [release](https://github.com/3dcadfreak/wovFC/releases) has the four compiled files
attached (built automatically on GitHub): `…_FC_Teensy40.hex`, `…_FC_ESP32.bin`, `…_Bridge_UART.bin` (bridge for
the Teensy) and `…_Bridge_SPI.bin` (bridge for ESP32 #1). They can be loaded with the firmware update over WiFi
in the configurator – first the bridge, then the flight controller. For the first installation or other board
settings, compile the sketches yourself as described below.

### 1. Flight controller: `firmware/wovFC43_FC`

The board you select decides the hardware variant automatically.

- **Teensy 4.0:** install Teensyduino. Board `Teensy 4.0`, CPU Speed `600 MHz`, USB Type `Serial`.
- **ESP32 #1:** Boards Manager `esp32 by Espressif Systems` version 3.x. Board `ESP32 S3 Zero` (search “S3 Zero” in the board list),
  USB CDC On Boot `Enabled`. Use a partition scheme with OTA if you want firmware updates over WiFi
  (e.g. the same as for the bridge).

### 2. Bridge: `firmware/wovFC43_Bridge`

1. Set the hardware variant at the top of the sketch: `#define WOVFC_LINK_SPI 1` for variant B (2 × ESP32),
   `0` for variant A (Teensy).
2. Boards Manager `esp32 by Espressif Systems` 3.x, Board `ESP32 S3 Zero` (search “S3 Zero” in the board list), USB CDC On Boot `Enabled`,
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
`calib`, `level`, `imuacc`, `curcal`, `status`, `mtest`, `stest`, `esccal`, `gps`, `gpstest`, `stats`, `ver` and more. The full list is
in the header of the flight controller sketch.

## Overlay Studio

[`tools/overlay-studio/index.html`](tools/overlay-studio/index.html) runs entirely in the browser (Chrome, Edge,
Safari 16.4+), also [online](https://3dcadfreak.github.io/wovFC/overlay-studio/?lang=en). Drop a wovFC `.bin` log in, choose the boxes (artificial horizon, tilt/transition, speed, altitude,
power, sticks, GPS track …), arrange them, and export an H.264 MP4 on green background to lay over your flight
video. The user interface is available in English and German.

## Development

- Version numbers are shared by both sketches and the configurator (`wovFC43_FC` ↔ `wovFC43_Bridge`).
- Every push is compiled on GitHub for all four variants ([Actions](https://github.com/3dcadfreak/wovFC/actions));
  a published release gets the compiled files attached. The online demo is published from `configurator/`,
  `tools/overlay-studio/` and `demo/` to GitHub Pages ([workflow](.github/workflows/pages.yml)).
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
