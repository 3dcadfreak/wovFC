<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wovFC_logo_dark.svg">
  <img src="docs/img/wovFC_logo.svg" alt="wovFC" width="320">
</picture></p>

<p align="center"><b>Fluglageregelung für Multikopter, Flugzeuge und VTOLs, mit Web-Konfigurator, SD-Fluglog und Flugbericht.</b><br>
<a href="README.md">English</a> · <a href="CHANGELOG.md">Changelog</a> · Lizenz: <a href="LICENSE">GPL-3.0-or-later</a><br>
<a href="https://github.com/3dcadfreak/wovFC/actions/workflows/build.yml"><img src="https://github.com/3dcadfreak/wovFC/actions/workflows/build.yml/badge.svg" alt="Build firmware"></a></p>

---

wovFC ist eine selbst entwickelte Flugsteuerungs-Firmware. Sie ist **kein Autopilot**, sondern eine
Fluglageregelung, die in schwierigen Flugsituationen unterstützt; der Pilot behält die Kontrolle. Eine
VTOL-Transition lässt sich jederzeit mit den Knüppeln korrigieren, auch Flug im teilweise gekippten Zustand ist
möglich.

Besonderheit: Die IMU kann in beliebigem Winkel eingebaut und **im Flug virtuell gekippt** werden. Damit sind
Tailsitter und andere VTOL-Layouts möglich, die ArduPilot oder iNav so nicht vorsehen.

> ⚠️ **Experimentelle Software, Nutzung auf eigene Gefahr.** Bei Tests am Tisch, Motortest und ESC-Kalibrierung
> immer die Propeller abnehmen. Keinerlei Gewährleistung (siehe [LICENSE](LICENSE)).

## Online ausprobieren

Ganz ohne Hardware: Der Konfigurator läuft im Demo-Modus mit simulierten Daten direkt im Browser.

- **[Online-Demo-Seite](https://3dcadfreak.github.io/wovFC/?lang=de)** – Übersicht mit allen Links
- **[Flugvideo auf YouTube](https://youtu.be/wXkVFewqWEg)** – Goblin130 mit dem Overlay aus dem Overlay Studio
- **[Konfigurator im Demo-Modus](https://3dcadfreak.github.io/wovFC/configurator/?demo)** – alle Tabs, Live-Ansicht, OSD-Editor, Parameter
- **[Log-Viewer mit einem echten Flug](https://3dcadfreak.github.io/wovFC/configurator/?demo&log=../demo/wovFC_log00063.bin)** (Goblin130,
  Bicopter-Tailsitter, 4 min mit 14 Transitionen) – 3D-Wiedergabe und Diagramme, das Log öffnet sich von selbst
  ([Log herunterladen](demo/wovFC_log00063.bin))
- **[Overlay Studio mit demselben Flug](https://3dcadfreak.github.io/wovFC/overlay-studio/?lang=de&log=../demo/wovFC_log00063.bin)** – Boxen
  anordnen und als Green-Screen-MP4 exportieren (Chrome, Edge, Safari ab 16.4)

## Screenshots

<p align="center"><a href="https://youtu.be/wXkVFewqWEg"><img src="docs/img/video.jpg" alt="Flugvideo mit Overlay aus dem Overlay Studio (Goblin130, Bicopter-Tailsitter)" width="100%"></a></p>
<p align="center"><i>Flugvideo mit Overlay aus dem Overlay Studio (Goblin130, Bicopter-Tailsitter) – <a href="https://youtu.be/wXkVFewqWEg">▶ auf YouTube ansehen</a></i></p>

<p align="center"><img src="docs/img/logview.jpg" alt="Log-Viewer mit 3D-Wiedergabe und Diagrammen" width="100%"></p>
<p align="center"><i>Log-Viewer mit 3D-Wiedergabe und Diagrammen</i></p>

| Live-Ansicht | OSD-Editor |
|---|---|
| <img src="docs/img/live.jpg" alt="Live-Ansicht"> | <img src="docs/img/osd.jpg" alt="OSD-Editor"> |

| Overlay Studio | Firmware-Update über WLAN |
|---|---|
| <img src="docs/img/overlay-studio.jpg" alt="Overlay Studio"> | <img src="docs/img/firmware.jpg" alt="Firmware-Update über WLAN"> |

| Flugbericht (PDF, im Modell erstellt) | | |
|---|---|---|
| <img src="docs/img/flight-report-1.jpg" alt="Flugbericht (PDF, im Modell erstellt) 1"> | <img src="docs/img/flight-report-2.jpg" alt="Flugbericht (PDF, im Modell erstellt) 2"> | <img src="docs/img/flight-report-3.jpg" alt="Flugbericht (PDF, im Modell erstellt) 3"> |

## Funktionen

- **Mixer:** Quad X, Bicopter-Tailsitter, Quad-VTOL (Flugzeug + Quad X, auch V-Leitwerk), eigener Tabellen-Mixer;
  Schwebe- und Vorwärtsflug-Mixer werden in der Transition überblendet (Schalter oder Poti am Sender)
- **Regelung:** Angle und Rate, Air Mode, Feedforward, eigene Rates / Trimmung / PID-Satz für den Vorwärtsflug,
  Gieren im Vorwärtsflug über Schubdifferenz
- **Filter:** Gyro- und D-Tiefpass, Notch-Filter, dynamischer Notch, Gyro-Spektrum
- **Empfänger:** ELRS über CRSF (mit Telemetrie zum Sender) oder SBUS
- **ESC-Protokolle:** PWM, OneShot125, DShot300, DShot600; bis zu 5 Motoren und 4 Servos
- **GPS:** u-blox (UBX, Rückfall auf NMEA), Home, Entfernung, Geschwindigkeit
- **FPV-OSD:** MSP DisplayPort (DJI mit wtfos msp-osd, HDZero, Walksnail), Betaflight- oder ArduPilot-Schrift,
  HD 50 × 18 oder FHD 60 × 22, OSD-Editor mit Drag & Drop, künstlicher Horizont, Flugstatistik-Seite
- **Fluglog:** ArduPilot-DataFlash-Format (`.bin`) auf microSD, lesbar mit gängigen Log-Tools
- **Flugbericht:** PDF, nach jedem Flug im Modell erstellt (Einstellungen, Statistik, Spektren, PID-Analyse)
- **Web-Konfigurator:** eine HTML-Seite, Deutsch und Englisch; über WLAN (Handy, iPad) oder USB (Chrome / Edge mit
  Web Serial); integrierter Log-Viewer; Firmware-Update über WLAN für beide Controller
- **Akku:** Spannung über Spannungsteiler; optional analoger Stromsensor (z. B. ACS72981) mit verbrauchten mAh,
  Restladung aus der Akkukapazität und Warnung bei niedriger Ladung (OSD, Telemetrie, LED, Fluglog, Bericht)
- **Einrichtungshilfe:** IMU-Einbaulage automatisch aus zwei Lagen bestimmen; Level-Kalibrierung
- **GPS-Track-Export:** KML für Google Earth (3D, nach Flugphase eingefärbt) und GPX, direkt aus dem Log-Viewer
- Transitions- und Flugstatistik

## Hardware

Zwei Hardware-Varianten, **dieselben Sketches** (seit v0.41):

| | Variante A: Teensy + ESP32 | Variante B: 2 × ESP32 |
|---|---|---|
| Flugsteuerung | Teensy 4.0 | ESP32 Nr. 1: ESP32 S3 Zero |
| Bridge (WLAN, SD, Bericht) | ESP32 S3 Zero | ESP32 Nr. 2: ESP32 S3 Zero |
| Verbindung | 2 UARTs | SPI, 8 MHz |
| FPV-OSD zeichnet | Teensy (Serial7) | ESP32 Nr. 2 |
| Trägerplatine | wovFC-Trägerplatine v2.4 | wovFC-Trägerplatine v1.0 |
| Verkabelung | [PDF](docs/wiring/wovFC_Verkabelung_Teensy_ESP32.pdf) ([Englisch](docs/wiring/wovFC_Wiring_Teensy_ESP32.pdf)) | [PDF](docs/wiring/wovFC_Verkabelung_v1.0_ESP32x2.pdf) ([Englisch](docs/wiring/wovFC_Wiring_v1.0_ESP32x2.pdf)) |

Gemeinsam: IMU MPU6050 (GY-521, I2C), ELRS-Empfänger (CRSF oder SBUS), microSD-Modul Adafruit 4682, optional
u-blox-GPS, optional Spannungsteiler für die Akkuspannung, optional analoger Stromsensor mit 3,3-V-Versorgung
(z. B. Pololu ACS72981-100U3; Ausgang an Teensy-Pad 24 / ESP32 GPIO2), 5-V-BEC. Die ESP32-Bridge wird über eine
Schottky-Diode (z. B. 1N5819) vom BEC versorgt.

Die vollständige Pinbelegung steht im Kopf von [`wovFC43_FC.ino`](firmware/wovFC43_FC/wovFC43_FC.ino) und
[`wovFC43_Bridge.ino`](firmware/wovFC43_Bridge/wovFC43_Bridge.ino).

## Aufbau des Repositorys

```
firmware/wovFC43_FC/        Flugsteuerung (Teensy 4.0 oder ESP32 Nr. 1)
firmware/wovFC43_Bridge/    Bridge (ESP32 S3 Zero): WLAN, Konfigurator, SD-Log, PDF-Bericht, OTA, OSD (Variante B)
configurator/index.html     Web-Konfigurator inkl. Log-Viewer (auch gzip-komprimiert im Bridge-Sketch eingebettet)
tools/overlay-studio/       macht aus einem Fluglog ein Green-Screen-Overlay-Video (MP4) für den Videoschnitt
docs/wiring/                Verkabelungspläne beider Varianten (PDF, Deutsch und Englisch)
```

## Erste Schritte

Für beide Sketches sind keine zusätzlichen Bibliotheken nötig.

**Fertige Firmware:** An jedem [Release](https://github.com/3dcadfreak/wovFC/releases) hängen die vier fertig
übersetzten Dateien (automatisch auf GitHub gebaut): `…_FC_Teensy40.hex`, `…_FC_ESP32.bin`, `…_Bridge_UART.bin`
(Bridge für den Teensy) und `…_Bridge_SPI.bin` (Bridge für ESP32 Nr. 1). Sie lassen sich mit dem Firmware-Update
über WLAN im Konfigurator laden – zuerst die Bridge, dann die Flugsteuerung. Für die Erstinstallation oder andere
Board-Einstellungen die Sketches wie unten beschrieben selbst übersetzen.

### 1. Flugsteuerung: `firmware/wovFC43_FC`

Das gewählte Board bestimmt die Hardware-Variante automatisch.

- **Teensy 4.0:** Teensyduino installieren. Board `Teensy 4.0`, CPU Speed `600 MHz`, USB Type `Serial`.
- **ESP32 Nr. 1:** Boardverwalter `esp32 by Espressif Systems` Version 3.x. Board `ESP32 S3 Zero` (in der Boardliste nach „S3 Zero“ suchen),
  USB CDC On Boot `Enabled`. Für Firmware-Updates über WLAN ein Partitionsschema mit OTA wählen
  (z. B. dasselbe wie bei der Bridge).

### 2. Bridge: `firmware/wovFC43_Bridge`

1. Oben im Sketch die Variante einstellen: `#define WOVFC_LINK_SPI 1` für Variante B (2 × ESP32),
   `0` für Variante A (Teensy).
2. Boardverwalter `esp32 by Espressif Systems` 3.x, Board `ESP32 S3 Zero` (in der Boardliste nach „S3 Zero“ suchen), USB CDC On Boot `Enabled`,
   PSRAM `Enabled`, Partition Scheme `Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)`.
3. Nach einer Änderung des Partitionsschemas das erste Mal per USB hochladen. Danach lassen sich beide
   Controller über WLAN aus dem Konfigurator aktualisieren.

### 3. Verbinden

- **WLAN:** einschalten, ca. 5 s warten, mit dem Netz **`wovFC`** verbinden (Standardpasswort **`wovFC123`**,
  änderbar über `AP_PASS` im Bridge-Sketch) und <http://wovfc.local> oder <http://192.168.4.1> öffnen.
  Bei iPhone / iPad mobile Daten ausschalten, falls die Seite nicht lädt.
- **USB:** `configurator/index.html` in Chrome oder Edge am Laptop öffnen und per Web Serial verbinden.

Das WLAN startet erst, wenn die Flugsteuerung es freigibt, und kann beim Scharfschalten automatisch abgeschaltet
werden (Parameter `wifi_armoff`), weil ELRS ebenfalls 2,4 GHz nutzt. Bei scharfgeschaltetem Modell ist der
Konfigurator gesperrt.

### Kanalbelegung (AETR, Standard)

1 Roll · 2 Nick · 3 Gas · 4 Gier · 5 Scharf (hoch = scharf) · 6 Modus (tief = Angle, hoch = Rate) ·
7 Transition (VTOL, wählbar mit `transition_ch`) · 8 OSD an/aus (`osd_ch`)

### Befehle über die serielle Schnittstelle

Über USB oder die Bridge, je eine Zeile: `help`, `dump`, `get`, `set`, `save`, `defaults`, `calib`, `level`,
`imuacc`, `curcal`, `status`, `mtest`, `stest`, `esccal`, `gps`, `gpstest`, `stats`, `ver` und weitere. Die vollständige Liste steht im
Kopf des Flugsteuerungs-Sketches.

## Overlay Studio

[`tools/overlay-studio/index.html`](tools/overlay-studio/index.html) läuft komplett im Browser (Chrome, Edge,
Safari ab 16.4), auch [online](https://3dcadfreak.github.io/wovFC/overlay-studio/?lang=de). wovFC-Log (`.bin`) hineinziehen, Boxen wählen (künstlicher Horizont, Tilt/Transition,
Geschwindigkeit, Höhe, Power, Sticks, GPS-Track …), anordnen und als H.264-MP4 auf grünem Hintergrund
exportieren, um es über das Flugvideo zu legen. Die Oberfläche gibt es auf Deutsch und Englisch.

## Entwicklung

- Die Versionsnummer gilt gemeinsam für beide Sketches und den Konfigurator (`wovFC43_FC` ↔ `wovFC43_Bridge`).
- Jeder Push wird auf GitHub für alle vier Varianten übersetzt ([Actions](https://github.com/3dcadfreak/wovFC/actions));
  ein veröffentlichter Release bekommt die fertigen Dateien angehängt. Die Online-Demo wird aus `configurator/`,
  `tools/overlay-studio/` und `demo/` auf GitHub Pages veröffentlicht ([Workflow](.github/workflows/pages.yml)).
- Die Konfigurator-Seite liegt doppelt vor: als `configurator/index.html` und gzip-komprimiert im Array `PAGE_GZ`
  des Bridge-Sketches. Jede Änderung an der Seite muss in beiden landen.
- Code-Kommentare und alle Texte der Firmware sind englisch (seit v0.42). Konfigurator und Flugbericht sind
  zweisprachig (Parameter `lang`); auf Deutsch übersetzt der Konfigurator die Meldungen der Firmware. OSD-Texte
  immer englisch.

## Lizenz

Copyright © 2026 Wolfgang "WOV" Vogel.

wovFC ist freie Software unter der GNU General Public License, Version 3 oder (nach Wahl) jeder späteren Version,
OHNE JEDE GEWÄHRLEISTUNG. Details in [LICENSE](LICENSE).

Das wov- / wovFC-Logo ist ein eigenes Zeichen des Autors.
