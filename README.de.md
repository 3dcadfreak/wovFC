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
- **[Bodenstation-Emulator](https://3dcadfreak.github.io/wovFC/ground/?lang=de)** – das runde Display mit Drehknopf,
  Demo-Flug, Menüs, Parameter, Statistik und WLAN-Update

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
  HD 50 × 18 oder FHD 60 × 22, OSD-Editor mit Drag & Drop, künstlicher Horizont, Flugstatistik-Seite; mit wtfos
  wahlweise die wovFC-Schrift mit dem wovFC-Logo nach dem Einschalten und einem kleinen Logo im Flug (im
  Konfigurator aus der ArduPilot-Schrift erstellt)
- **Fluglog:** ArduPilot-DataFlash-Format (`.bin`) auf microSD, lesbar mit gängigen Log-Tools
- **Flugbericht:** PDF, nach jedem Flug im Modell erstellt (Einstellungen, Statistik, Spektren, PID-Analyse)
- **Web-Konfigurator:** eine HTML-Seite, Deutsch und Englisch; über WLAN (Handy, iPad) oder USB (Chrome / Edge mit
  Web Serial); integrierter Log-Viewer; Firmware-Update über WLAN für beide Controller
- **Akku:** Spannung über Spannungsteiler; optional I2C-Stromsensor (Matek I2C-INA-BM, misst auch die Spannung) mit verbrauchten mAh,
  Restladung aus der Akkukapazität und Warnung bei niedriger Ladung (OSD, Telemetrie, LED, Fluglog, Bericht)
- **Einrichtungshilfe:** IMU-Einbaulage automatisch aus zwei Lagen bestimmen; Level-Kalibrierung
- **GPS-Track-Export:** KML für Google Earth (3D, nach Flugphase eingefärbt) und GPX, direkt aus dem Log-Viewer
- **Bodenstation (optional):** Elecrow CrowPanel 2,1" Runddisplay mit Drehknopf, per ESP-NOW mit der Bridge
  verbunden: künstlicher Horizont am Boden und (abschaltbar) im Flug; nach der Landung Flugstatistik, die wichtigsten
  Einstellungen (PID, Raten, Transition, Akku, OSD / Log), Kalibrieren und Speichern
- Transitions- und Flugstatistik

## Hardware

Zwei ESP32 S3 Zero auf der wovFC-Trägerplatine v1.0 (seit v0.46.0 die einzige Hardware; die Teensy-4.0-Variante
endet mit v0.45.13; die letzte veröffentlichte Version mit Teensy-Unterstützung ist v0.43, siehe Tag `v0.43`):

| | |
|---|---|
| Flugsteuerung | ESP32 Nr. 1: ESP32 S3 Zero |
| Bridge (WLAN, SD, Bericht, OSD, BLE) | ESP32 Nr. 2: ESP32 S3 Zero |
| Verbindung | SPI, 8 MHz |
| Trägerplatine | wovFC-Trägerplatine v1.0 |
| Verkabelung | [PDF](docs/wiring/wovFC_Verkabelung_v1.0_ESP32x2.pdf) ([Englisch](docs/wiring/wovFC_Wiring_v1.0_ESP32x2.pdf)) |

Gemeinsam: IMU MPU6050 (GY-521, I2C), ELRS-Empfänger (CRSF oder SBUS), microSD-Modul Adafruit 4682, optional
u-blox-GPS, Spannungsteiler für die Akkuspannung (auf der Trägerplatine) oder I2C-Stromsensor Matek I2C-INA-BM (am
I2C-Bus der MPU6050, sein 5V-Pin an 4–9 V), 5-V-BEC. Die ESP32-Bridge wird über eine
Schottky-Diode (z. B. 1N5819) vom BEC versorgt.

Die vollständige Pinbelegung steht im Kopf von [`wovFC46_FC.ino`](firmware/wovFC46_FC/wovFC46_FC.ino) und
[`wovFC46_Bridge.ino`](firmware/wovFC46_Bridge/wovFC46_Bridge.ino).

### Fotos

| | |
|---|---|
| <img src="docs/img/hardware/carrier_board_top.jpg" alt="Trägerplatine v1.0, Oberseite"> | <img src="docs/img/hardware/carrier_board_bottom.jpg" alt="Trägerplatine v1.0, Unterseite"> |
| Trägerplatine v1.0, oben: ESP32 Nr. 1 (Fluglage), ESP32 Nr. 2 (WLAN / SD / OSD), GY-521, Ausgänge M1–M5 und S1–S4 | Unterseite: microSD-Modul Adafruit 4682 |
| <img src="docs/img/hardware/parts.jpg" alt="Bauteile einer wovFC"> | <img src="docs/img/hardware/carrier_board_sd.jpg" alt="Bestückte Platine mit microSD-Modul"> |
| Alle Teile: 2 × ESP32 S3 Zero, GY-521 (MPU6050), Spannungsteiler 47k / 4k7, Schottky-Diode 1N5819, microSD-Modul | Bestückt, Unterseite mit dem microSD-Modul |
| <img src="docs/img/hardware/housing_open.jpg" alt="Bestückte wovFC im Gehäuse, ohne Deckel"> | <img src="docs/img/hardware/housing_closed_top.jpg" alt="wovFC im geschlossenen Gehäuse"> |
| Im Gehäuse, Deckel abgenommen | Geschlossen: beide USB-C-Buchsen und alle Stiftleisten bleiben erreichbar |

### Gehäuse (3D-Druck)

STL-Dateien in [`hardware/housing/`](hardware/housing/), außen etwa 72 × 35 mm:

- `wovFC_ESP32_base.stl` – Unterteil (10 mm hoch)
- `lid/wovFC_ESP32_lid.stl` – Deckel (9,6 mm hoch) mit Ausschnitten für beide USB-C-Buchsen und die Stiftleisten
- `lid/wovFC_ESP32_lid_inlay_*.stl` – Logo-Einlagen, 0,3 mm, für den Mehrfarbdruck: `black` = „wov“, `blue` = obere
  Hälfte von „FC“, `gold` = untere Hälfte von „FC“. Den Deckel zusammen mit allen Einlagen als **ein Objekt aus
  mehreren Teilen** laden (Bambu Studio, OrcaSlicer, PrusaSlicer) und jedem Teil sein Filament zuweisen. Für einen
  einfarbigen Druck reicht der Deckel allein.

## Aufbau des Repositorys

```
firmware/wovFC46_FC/        Flugsteuerung (ESP32 Nr. 1)
firmware/wovFC46_Bridge/    Bridge (ESP32 S3 Zero): WLAN, Konfigurator, SD-Log, PDF-Bericht, OTA, OSD, BLE
firmware/wovFC46_Ground/    Bodenstation (optional): CrowPanel 2,1" oder Waveshare Knob 1,8", ESP-NOW
configurator/index.html     Web-Konfigurator inkl. Log-Viewer (auch gzip-komprimiert im Bridge-Sketch eingebettet)
tools/overlay-studio/       macht aus einem Fluglog ein Green-Screen-Overlay-Video (MP4) für den Videoschnitt
tools/ground-emulator/      die Bodenstation im Browser, mit Demo-Modus
hardware/housing/           3D-druckbares Gehäuse (STL): Unterteil, Deckel und Logo-Einlagen
docs/wiring/                Verkabelungspläne (PDF, Deutsch und Englisch)
docs/img/hardware/          Fotos der Trägerplatine und des Gehäuses
```

## Erste Schritte

Die Flugsteuerung braucht keine zusätzlichen Bibliotheken. Die Bridge braucht seit v0.45.0 *NimBLE-Arduino* von
h2zero, Version 2.x (Bluetooth LE für wovWatch; mit `#define WOVFC_BLE 0` ohne BLE und ohne Bibliothek). Die
optionale Bodenstation braucht *GFX Library for Arduino* (beide im Bibliotheksverwalter).

**Fertige Firmware:** An jedem [Release](https://github.com/3dcadfreak/wovFC/releases) hängen die fertig
übersetzten Dateien (automatisch auf GitHub gebaut): `…_FC.bin`, `…_Bridge.bin`, ab v0.44 auch
`…_Ground_CrowPanel21.bin` bzw. `…_Ground_Knob18.bin` (Bodenstation). Sie lassen sich mit dem Firmware-Update
über WLAN im Konfigurator laden – zuerst die Bridge, dann die Flugsteuerung. Für die Erstinstallation oder andere
Board-Einstellungen die Sketches wie unten beschrieben selbst übersetzen.

**Board-Einstellungen:** Die Arduino IDE merkt sich Board und Optionen je Sketch, und zwar über den Pfad des
Sketch-Ordners. Am besten einen **festen Arbeitsordner** verwenden und neue Versionen dort hineinkopieren (Dateien
überschreiben, Ordner nicht umbenennen) – dann bleiben die Einstellungen erhalten. Jeder Sketch-Ordner enthält
außerdem eine `sketch.yaml` mit den richtigen Einstellungen: `arduino-cli compile -e .` im Sketch-Ordner nimmt sie
von dort (die IDE liest diese Datei nicht).

### 1. Flugsteuerung: `firmware/wovFC46_FC`

- **ESP32 Nr. 1:** Boardverwalter `esp32 by Espressif Systems` Version 3.x. Board `ESP32 S3 Zero` (in der Boardliste nach „S3 Zero“ suchen),
  USB CDC On Boot `Enabled`. Für Firmware-Updates über WLAN ein Partitionsschema mit OTA wählen
  (z. B. dasselbe wie bei der Bridge).

### 2. Bridge: `firmware/wovFC46_Bridge`

1. Boardverwalter `esp32 by Espressif Systems` 3.x, Board `ESP32 S3 Zero` (in der Boardliste nach „S3 Zero“ suchen), USB CDC On Boot `Enabled`,
   PSRAM `Enabled`, Partition Scheme `Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)`.
2. Bibliothek *NimBLE-Arduino* (h2zero, 2.x) installieren – für Bluetooth LE zur Apple-Watch-App **wovWatch**
   (siehe unten). Ohne Uhr: `#define WOVFC_BLE 0` oben im Sketch, dann geht es auch ohne die Bibliothek.
3. Nach einer Änderung des Partitionsschemas das erste Mal per USB hochladen. Danach lassen sich beide
   Controller über WLAN aus dem Konfigurator aktualisieren.

**Bluetooth LE für wovWatch (seit v0.45.0, Bridge v0.23):** Die Bridge bietet dieselben Pakete wie für die
ESP-NOW-Bodenstation zusätzlich in einem BLE-Dienst an (Service `77F0C000-5747-4A1D-9C55-776F76464300`). Die
Apple-Watch-App wovWatch zeigt damit Horizont, Parameter, Kanäle und GPS wie die Bodenstation. Es gelten dieselben
Funkregeln: BLE ist an, solange das WLAN an ist; im Flug nur, wenn die Uhr den Horizont im Flug anfordert. Das
Lagepaket enthält jetzt zusätzlich Akkuspannung und Akkuwarnung (ältere Bodenstationen lesen nur den Anfang).

### 3. Verbinden

- **WLAN:** einschalten, ca. 5 s warten, mit dem Netz **`wovFC`** verbinden (Standardpasswort **`wovFC123`**,
  änderbar über `AP_PASS` im Bridge-Sketch) und <http://wovfc.local> oder <http://192.168.4.1> öffnen.
  Bei iPhone / iPad mobile Daten ausschalten, falls die Seite nicht lädt.
- **USB:** `configurator/index.html` in Chrome oder Edge am Laptop öffnen und per Web Serial verbinden.

Das WLAN startet erst, wenn die Flugsteuerung es freigibt, und kann beim Scharfschalten automatisch abgeschaltet
werden (Parameter `wifi_armoff`), weil ELRS ebenfalls 2,4 GHz nutzt. Bei scharfgeschaltetem Modell ist der
Konfigurator gesperrt.

### 4. Bodenstation (optional): `firmware/wovFC46_Ground`

Ein [Elecrow CrowPanel 2,1" ESP32-S3 Rotary-Display](https://github.com/Elecrow-RD/CrowPanel-2.1inch-HMI-ESP32-Rotary-Display-480-480-IPS-Round-Touch-Knob-Screen)
(480 × 480 rundes IPS, Drehknopf mit Taster, Touch, USB-C) oder – seit v0.44.7 – ein
[Waveshare ESP32-S3-Knob-Touch-LCD-1.8](https://www.waveshare.com/esp32-s3-knob-touch-lcd-1.8.htm) (360 × 360 rundes IPS,
Drehknopf ohne Taster, Touch) wird zur Bodenstation für den Flugplatz. Alle Seiten sind auf beiden gleich, auf dem
kleineren Display in 3/4-Größe. Welches Display: `#define GS_BOARD` oben im Sketch (1 = CrowPanel, 2 = Waveshare;
mit arduino-cli: `--build-property "compiler.cpp.extra_flags=-DGS_BOARD=2"`). Beim Waveshare ersetzt Tippen auf
das Display das Drücken des Knopfs, Halten = zurück.

- **Künstlicher Horizont** (dasselbe Instrument wie im Konfigurator) am Boden und, wenn *Horizont im Flug* an ist,
  auch im Flug.
- **Konfigurator nach der Landung:** Kanäle (Empfänger und Ausgänge live), GPS (Satelliten und GPS-Test live), Flugstatistik, PID Schwebe- / Vorwärtsflug, Raten und Winkel, Transition,
  Akku, OSD / Log / WLAN, IMU- und Level-Kalibrierung, Strom-Nullpunkt, Speichern. Drehen = auswählen oder Wert
  ändern, Drücken = öffnen oder übernehmen, Halten = zurück; Touch geht auch. Die Sprache folgt dem Konfigurator
  (`lang`).
- **Verbindung:** ESP-NOW zur Bridge auf WLAN-Kanal 1, ohne Router. Beim ersten Mal koppelt die Station mit der
  ersten Bridge, die antwortet; *Bodenstation → Koppeln* nimmt die mit dem stärksten Signal.
- **Im Flug** (mit `wifi_armoff` = 1) schaltet die Bridge den Access Point wie bisher ab. Ist *Horizont im Flug* an,
  bleibt der Funk nur für die Fluglage an (20 Pakete à 10 Byte pro Sekunde, kleine Leistung). ELRS nutzt ebenfalls
  2,4 GHz: vor dem ersten Flug einen Reichweitentest mit eingeschalteter Station machen. Ausgeschaltet bleibt die
  Bridge im Flug wie bisher still.

- **Firmware-Update per WLAN:** *Bodenstation → Firmware-Update* öffnet das eigene WLAN `wovGS` (Passwort
  `wovGS123`). QR-Code am Display mit dem Handy scannen, die Update-Seite öffnet sich von selbst (sonst
  `http://wovGS.local` oder `http://192.168.4.1`), `…_Ground_CrowPanel21.bin` bzw. `…_Ground_Knob18.bin` senden; der Ring zeigt den Fortschritt, danach Neustart. Nur
  Firmware der Bodenstation für das eigene Display wird angenommen, ein abgebrochenes Update lässt die alte Firmware laufen. Das erste
  Aufspielen geht per USB.

Ohne Hardware ausprobieren: [Bodenstation-Emulator](https://3dcadfreak.github.io/wovFC/ground/?lang=de) (Demo-Flug,
Menüs, Parameter, Statistik, WLAN-Update; Datei `tools/ground-emulator/index.html`).

Board `ESP32S3 Dev Module`, Flash Size `16MB`, PSRAM `OPI PSRAM`, Partition Scheme `16M Flash (2MB APP/12.5MB FATFS)` (zwei Programmplätze),
USB CDC On Boot `Enabled`; Bibliothek *GFX Library for Arduino* ab 1.6. Braucht Bridge v0.22 und FC v0.44.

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

- Die Versionsnummer gilt gemeinsam für alle Sketches und den Konfigurator (`wovFC46_FC` ↔ `wovFC46_Bridge` ↔
  `wovFC46_Ground`): v0.46.0, v0.46.1 … für kleine Änderungen; die Ordnernamen tragen die Hauptversion.
- Jeder Push wird auf GitHub übersetzt (FC, Bridge, beide Bodenstationen) ([Actions](https://github.com/3dcadfreak/wovFC/actions));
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
