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
- **[Ground station emulator](https://3dcadfreak.github.io/wovFC/ground/?lang=en)** – the round display with knob,
  demo flight, menus, parameters, statistics and WiFi update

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
  HD 50 × 18 or FHD 60 × 22, drag-and-drop OSD editor, artificial horizon, flight statistics page; with wtfos
  optionally the wovFC font with the wovFC logo after switching on and a small logo in flight (made in the
  configurator from the ArduPilot font)
- **Flight log:** ArduPilot DataFlash format (`.bin`) on microSD, readable by common log tools
- **Flight report:** PDF generated on the vehicle after each flight (settings, statistics, spectra, PID analysis)
- **Web configurator:** one HTML page, German and English; over WiFi (phone, iPad) or USB (Chrome / Edge with
  Web Serial); built-in log viewer; firmware update over WiFi for both controllers
- **Battery:** voltage via voltage divider; optional I2C current sensor (Matek I2C-INA-BM, also measures the voltage) with used mAh,
  remaining charge from the battery capacity and a low charge warning (OSD, telemetry, LED, flight log, report)
- **Setup help:** IMU mounting angles detected automatically from two attitudes; level calibration
- **GPS track export:** KML for Google Earth (3D, coloured by flight phase) and GPX, straight from the log viewer
- **Ground station (optional):** Elecrow CrowPanel 2.1" round display with knob, connected to the bridge by
  ESP-NOW: artificial horizon on the ground and (switchable) in flight; after landing flight statistics, the most
  important settings (PID, rates, transition, battery, OSD / log), calibration and saving
- Transition statistics, flight statistics

## Hardware

Two ESP32 S3 Zero on the wovFC carrier board v1.0 (since v0.46.0 the only hardware; the Teensy 4.0 variant ended
with v0.45.13; the last published version with Teensy support is v0.43, see the tag `v0.43`):

| | |
|---|---|
| Flight controller | ESP32 #1: ESP32 S3 Zero |
| Bridge (WiFi, SD, report, OSD, BLE) | ESP32 #2: ESP32 S3 Zero |
| Link | SPI, 8 MHz |
| Carrier board | wovFC carrier board v1.0 |
| Wiring | [PDF](docs/wiring/wovFC_Wiring_v1.0_ESP32x2.pdf) ([German](docs/wiring/wovFC_Verkabelung_v1.0_ESP32x2.pdf)) |

Common parts: MPU6050 IMU (GY-521, I2C), ELRS receiver (CRSF or SBUS), Adafruit 4682 microSD breakout,
optional u-blox GPS, voltage divider for the battery voltage (on the carrier board) or the I2C current sensor Matek
I2C-INA-BM (on the I2C bus of the MPU6050, its 5V pin to 4–9 V), 5 V BEC. The ESP32 bridge is supplied from
the BEC through a Schottky diode (e.g. 1N5819).

Full pin assignments are in the header of [`wovFC46_FC.ino`](firmware/wovFC46_FC/wovFC46_FC.ino) and
[`wovFC46_Bridge.ino`](firmware/wovFC46_Bridge/wovFC46_Bridge.ino).

### Photos

| | |
|---|---|
| <img src="docs/img/hardware/carrier_board_top.jpg" alt="Carrier board v1.0, top side"> | <img src="docs/img/hardware/carrier_board_bottom.jpg" alt="Carrier board v1.0, bottom side"> |
| Carrier board v1.0, top: ESP32 #1 (flight control), ESP32 #2 (WiFi / SD / OSD), GY-521, outputs M1–M5 and S1–S4 | Bottom: Adafruit 4682 microSD breakout |
| <img src="docs/img/hardware/parts.jpg" alt="Parts of a wovFC"> | <img src="docs/img/hardware/carrier_board_sd.jpg" alt="Assembled board with microSD breakout"> |
| All parts: 2 × ESP32 S3 Zero, GY-521 (MPU6050), voltage divider 47k / 4k7, Schottky diode 1N5819, microSD breakout | Assembled, bottom side with the microSD breakout |
| <img src="docs/img/hardware/housing_open.jpg" alt="Assembled wovFC in the housing, lid off"> | <img src="docs/img/hardware/housing_closed_top.jpg" alt="wovFC in the closed housing"> |
| In the housing, lid off | Closed: both USB-C ports and all pin headers stay reachable |

### Housing (3D print)

STL files in [`hardware/housing/`](hardware/housing/), outside about 72 × 35 mm:

- `wovFC_ESP32_base.stl` – base (10 mm high)
- `lid/wovFC_ESP32_lid.stl` – lid (9.6 mm high) with openings for both USB-C ports and the pin headers
- `lid/wovFC_ESP32_lid_inlay_*.stl` – logo inlays, 0.3 mm, for a multi-colour print: `black` = “wov”, `blue` = upper
  half of “FC”, `gold` = lower half of “FC”. Load the lid together with all inlays as **one object with several
  parts** (Bambu Studio, OrcaSlicer, PrusaSlicer) and give each part its filament. For a single-colour print the lid
  alone is enough.

## Repository layout

```
firmware/wovFC46_FC/        flight controller sketch (ESP32 #1)
firmware/wovFC46_Bridge/    bridge sketch (ESP32 S3 Zero): WiFi, configurator, SD log, PDF report, OTA, OSD, BLE
firmware/wovFC46_Ground/    ground station sketch (optional): CrowPanel 2.1" or Waveshare knob 1.8", ESP-NOW
configurator/index.html     web configurator incl. log viewer (also embedded gzip-compressed in the bridge sketch)
tools/overlay-studio/       turns a flight log into a green-screen video overlay (MP4) for video editing
tools/ground-emulator/      the ground station in the browser, with demo mode
hardware/housing/           3D-printable housing (STL), base, lid and logo inlays
docs/wiring/                wiring sheets (PDF, English and German)
docs/img/hardware/          photos of the carrier board and the housing
docs/pages/                 landing page of the online demo (GitHub Pages)
demo/                       demo flight log for the online demo
.github/workflows/          automatic build of the firmware, publishing of the online demo
```

## Getting started

The flight controller needs no external libraries. Since v0.45.0 the bridge needs *NimBLE-Arduino* by h2zero,
version 2.x (Bluetooth LE for wovWatch; with `#define WOVFC_BLE 0` without BLE and without the library). The
optional ground station needs *GFX Library for Arduino* (both in the Library Manager).

**Ready-made firmware:** every [release](https://github.com/3dcadfreak/wovFC/releases) has the compiled files
attached (built automatically on GitHub): `…_FC.bin`, `…_Bridge.bin`, since v0.44 also `…_Ground_CrowPanel21.bin` / `…_Ground_Knob18.bin` (ground
station). They can be loaded with the firmware update over WiFi
in the configurator – first the bridge, then the flight controller. For the first installation or other board
settings, compile the sketches yourself as described below.

**Board settings:** the Arduino IDE remembers board and options per sketch, by the path of the sketch folder. Best
use a **fixed work folder** and copy new versions into it (overwrite the files, do not rename the folder) – then the
settings stay. Every sketch folder also contains a `sketch.yaml` with the right settings: `arduino-cli compile -e .`
in the sketch folder takes them from there (the IDE does not read this file).

### 1. Flight controller: `firmware/wovFC46_FC`

- **ESP32 #1:** Boards Manager `esp32 by Espressif Systems` version 3.x. Board `ESP32 S3 Zero` (search “S3 Zero” in the board list),
  USB CDC On Boot `Enabled`. Use a partition scheme with OTA if you want firmware updates over WiFi
  (e.g. the same as for the bridge).

### 2. Bridge: `firmware/wovFC46_Bridge`

1. Boards Manager `esp32 by Espressif Systems` 3.x, Board `ESP32 S3 Zero` (search “S3 Zero” in the board list), USB CDC On Boot `Enabled`,
   PSRAM `Enabled`, Partition Scheme `Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)`.
2. Install the library *NimBLE-Arduino* (h2zero, 2.x) – for Bluetooth LE to the Apple Watch app **wovWatch** (see
   below). Without a watch: `#define WOVFC_BLE 0` at the top of the sketch, then the library is not needed.
3. The first upload after changing the partition scheme must be done over USB. After that both controllers can
   be updated over WiFi from the configurator.

**Bluetooth LE for wovWatch (since v0.45.0, bridge v0.23):** the bridge offers the same packets as for the ESP-NOW
ground station also in a BLE service (service `77F0C000-5747-4A1D-9C55-776F76464300`). The Apple Watch app wovWatch
shows the horizon, parameters, channels and GPS like the ground station. The same radio rules apply: BLE is on while
the WiFi is on; in flight only if the watch asks for the horizon in flight. The attitude packet now also carries the
battery voltage and the battery warning (older ground stations read only the beginning).

### 3. Connect

- **WiFi:** power up, wait about 5 s, join the network **`wovFC`** (default password **`wovFC123`**, change
  `AP_PASS` in the bridge sketch if you like) and open <http://wovfc.local> or <http://192.168.4.1>.
  On iPhone / iPad switch off mobile data if the page does not load.
- **USB:** open `configurator/index.html` in Chrome or Edge on a laptop and connect via Web Serial.

WiFi starts only after the flight controller allows it and can be switched off automatically when arming
(parameter `wifi_armoff`), because ELRS also uses 2.4 GHz. The configurator is locked while the vehicle is armed.

### 4. Ground station (optional): `firmware/wovFC46_Ground`

An [Elecrow CrowPanel 2.1" ESP32-S3 rotary display](https://github.com/Elecrow-RD/CrowPanel-2.1inch-HMI-ESP32-Rotary-Display-480-480-IPS-Round-Touch-Knob-Screen)
(480 × 480 round IPS, knob with button, touch, USB-C) or – since v0.44.7 – a
[Waveshare ESP32-S3-Knob-Touch-LCD-1.8](https://www.waveshare.com/esp32-s3-knob-touch-lcd-1.8.htm) (360 × 360 round IPS,
knob without button, touch) becomes a ground station for the field. All screens are the same on both, on the
smaller display at 3/4 size. Which display: `#define GS_BOARD` at the top of the sketch (1 = CrowPanel,
2 = Waveshare; with arduino-cli: `--build-property "compiler.cpp.extra_flags=-DGS_BOARD=2"`). On the Waveshare a
tap on the display replaces pressing the knob, touch and hold = back.

- **Artificial horizon** (the same instrument as in the configurator) on the ground and, if *Horizon in flight* is
  on, also in flight.
- **Configurator after landing:** channels (receiver and outputs live), GPS (satellites and GPS test live), flight statistics, PID hover / forward flight, rates and angles, transition,
  battery, OSD / log / WiFi, IMU and level calibration, current zero point, save. Turn the knob to choose or change,
  press to open or apply, hold to go back; touch works too. Texts follow the language of the configurator (`lang`).
- **Connection:** ESP-NOW to the bridge on WiFi channel 1, no router. The first time the station pairs with the
  first bridge it hears; *Ground station → Pair* takes the strongest one.
- **In flight** (with `wifi_armoff` = 1) the bridge switches off the access point as before. If *Horizon in flight*
  is on, it keeps the radio on only for the attitude (20 packets of 10 bytes per second, low power). ELRS also uses
  2.4 GHz: do a range check with the station on before the first flight. Switch it off and the bridge stays silent
  in flight as before.

- **Firmware update over WiFi:** *Ground station → Firmware update* opens the station's own WiFi `wovGS` (password
  `wovGS123`). Scan the QR code on the display, the update page opens by itself (otherwise `http://wovGS.local` or
  `http://192.168.4.1`),
  send `…_Ground_CrowPanel21.bin` or `…_Ground_Knob18.bin`; the ring shows the progress, then the station restarts.
  Only ground station firmware for the own display is accepted, and a broken transfer leaves the old firmware running. The first upload is over USB.

Try it without hardware: [ground station emulator](https://3dcadfreak.github.io/wovFC/ground/) (demo flight, menus,
parameters, statistics, WiFi update; file `tools/ground-emulator/index.html`).

Board `ESP32S3 Dev Module`, Flash Size `16MB`, PSRAM `OPI PSRAM`, Partition Scheme `16M Flash (2MB APP/12.5MB FATFS)` (two app slots),
USB CDC On Boot `Enabled`; library *GFX Library for Arduino* 1.6 or newer. Needs bridge v0.22 and FC v0.44.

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

- Version numbers are shared by all sketches and the configurator (`wovFC46_FC` ↔ `wovFC46_Bridge` ↔
  `wovFC46_Ground`): v0.46.0, v0.46.1 … for small changes; the folder names carry the main version.
- Every push is compiled on GitHub (FC, bridge, both ground stations) ([Actions](https://github.com/3dcadfreak/wovFC/actions));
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
