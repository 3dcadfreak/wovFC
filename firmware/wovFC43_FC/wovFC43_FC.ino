// =====================================================================
//  wovFC  v0.43 -  flight controller with selectable mixer: Quad X, bicopter tailsitter, custom; VTOL transition
//  File wovFC43_FC.ino: ONE sketch for both hardware variants (selected automatically by the board in the Arduino IDE):
//    Teensy 4.0 (+ ESP32-S3 bridge on a UART)   or   ESP32 #1 = Waveshare ESP32-S3-Zero (+ ESP32 #2 on the SPI link)
//  MPU6050 (I2C)  |  ELRS receiver (SBUS or CRSF)
//
//  Copyright (C) 2026 Wolfgang "WOV" Vogel. Free software under the GNU General Public License v3.0 or later, WITHOUT ANY
//  WARRANTY. SPDX-License-Identifier: GPL-3.0-or-later. Full text: file LICENSE or https://www.gnu.org/licenses/gpl-3.0
//
//  NEW in v0.43: SETUP AND BATTERY.
//    - Command "imuacc": averaged acceleration in the sensor frame (0.5 s, hold still). The configurator uses two
//      measurements (reference attitude, front raised) to determine imu_roll / imu_pitch / imu_yaw automatically.
//    - Analog current sensor (cur_en, cur_scale mV/A, cur_offset mV; e.g. Pololu ACS72981-100U3: 26.4 mV/A, 330 mV)
//      on Teensy pad 24 (A10) / ESP32 GPIO2. Command "curcal" measures cur_offset (battery in, motors off).
//      Used capacity since plug-in; with bat_capacity the remaining charge (charge at plug-in from the resting
//      voltage minus the used mAh) and a warning below bat_warn_pct (OSD, LED, flight log, event list).
//      OSD elements current (osd_curr_pos) and used mAh (osd_mah_pos), charge in % from the mAh, statistics page
//      USED / MAX CURRENT. CRSF battery telemetry and MSP_ANALOG / MSP_BATTERY_STATE with current, mAh and capacity.
//      Flight log BAT with Curr, CurrTot (mAh) and RemPct (as ArduPilot). Live data: 3 fields at the end of TG.
//      Statistics (FX line, PDF report): used mAh, max. and mean current, remaining charge.
//    - Link data block to ESP32 #2 version 2 (288 bytes, current sensor). Update wovFC43_Bridge FIRST.
//
//  NEW in v0.42: ENGLISH. All texts of the flight controller are English: replies and errors of the commands,
//    "help", "status", "stats", "gpstest", ESC calibration, firmware update, arming refusals, mixer names and
//    output labels ("mixinfo", R line of the flight report) and the messages in the flight log (MSG, e.g.
//    "Trans fwd ...", "Mode RATE", "Date: ..." instead of "Datum: ..."). With lang = 0 the configurator shows
//    them in German (translation table in the configurator), the flight report of the bridge follows lang too.
//    No change to the control loop, the parameters or the EEPROM contents.
//
//  NEW in v0.41: MERGE. One flight control sketch (wovFC41_FC.ino) and one bridge sketch (wovFC41_Bridge.ino)
//    for both hardware variants, with the same functions:
//      Teensy 4.0 + ESP32-S3 bridge (UART, as up to v0.39)       ESP32 #1 + ESP32 #2 (SPI link, carrier board v1.0)
//    The variant follows from the board selected in the Arduino IDE (section 0). Everything that depends on the
//    hardware is marked with "#if WOVFC_TEENSY ... #else ... #endif" (pins, UARTs, outputs, IMU read, link to the
//    bridge, firmware update, LED strip, OSD output, background analyses). The rest (control loop, filters,
//    mixer, parameters, receiver, GPS, telemetry, statistics, flight log, commands) is shared.
//    The status line and "info" report the hardware ("H" line), so one configurator serves both.
//    Taken over from v0.40 for the Teensy too: configurator locked while armed, "looptime" (+ bench), CRSF
//    telemetry counters in "info", cos/sin of the transition angle only on a change.
//
//  NEW in v0.40 (ESP32 variant): port to two ESP32-S3-Zero. ESP32 #1 (this sketch): IMU, control loop, motors,
//    servos, receiver, GPS, battery; WiFi off; control loop on core 1, background analyses and the IMU read
//    (I2C, pipelined) on core 0; control loop code in IRAM. ESP32 #2 (bridge): WiFi, configurator, SD log, PDF
//    report, firmware update, FPV OSD. SPI link at 8 MHz (section 3b) carrying the command link, the flight
//    log and a data block for the OSD. Software clock instead of the coin cell RTC; firmware image = .bin
//    (OTA partition); DShot by software, PWM with LEDC, servos with MCPWM; status LED via RMT; EEPROM emulated.
//
//  Since v0.39: OSD editor and flight statistics on the OSD, OSD demo, reliable USB connection.
//    - OSD elements: parameters osd_<element>_pos (17, appended to the parameter table, EEPROM contents are kept):
//      position and on/off of every element. 0 = standard position (follows the grid), +2048 = own position
//      (column bits 0-5, row bits 6-10), +4096 = hidden. Editor with drag and drop in the new configurator tab "OSD".
//    - osd_res: OSD grid 0 = HD 50 x 18 (default), 1 = FHD 60 x 22 with smaller characters.
//    - osd_font: 0 = Betaflight font (FC answers "BTFL", as before), 1 = ArduPilot font (FC answers "ARDU", the
//      goggles use font_ardu_hd.png); all OSD symbols are translated to the codes of the chosen font.
//    - Artificial horizon (element osd_ah_pos, centre mark): ArduPilot font = line of dots, also steep with the
//      sideways dots; Betaflight font = dashed line (every 3rd column). osd_ah_mode: 0 = always, 1 = hover only,
//      2 = forward flight only. Follows the control frame (tailsitter: hover / airplane frame).
//    - Flight statistics: 30 s after disarming (flight of at least 5 s) the OSD shows flight time, max. speed,
//      height and distance, distance flown, min. cell and battery voltage, min. LQ and RSSI, max. g, link losses;
//      time enough to restart the recording of the DJI goggles. Ends at arming. Command "osdstats [0]" (preview).
//    - OSD demo, command "osddemo <0|1>": every element with simulated values (GPS, battery, ELRS link, flight time,
//      transition, home arrow), also without GPS, voltage divider or receiver; roll, pitch and heading come from
//      the IMU. Disarmed only, ends at arming and after 10 minutes, not saved; the OSD shows "DEMO".
//    - OSD texts always English; total voltage as "4S 16.3V" (the symbol 0x97 is a skull in the HD fonts).
//    - The OSD sends only changed characters (plus three full rows per frame) instead of clear + everything in
//      every frame: no flicker of elements with changing values when parts of a frame get lost on the way.
//    - USB: lines are written whole or not at all (no cut lines, no 120 ms USB timeout in the loop);
//      "mixinfo" is sent line by line, its terminator also carries the number of forward flight tables.
//    - Flight code identical to v0.38.
//
//  Since v0.38: FPV OSD with MSP DisplayPort on Serial7 (DJI Air Unit / Vista with wtfos msp-osd, HDZero, Walksnail).
//    - osd_en (0/1): MSP on Serial7, TX7 = pad 29 -> air unit RX, RX7 = pad 28 <- air unit TX, GND; 115200 baud.
//    - Grid HD 50 x 18 (wtfos "RealHD"). The FC answers as Betaflight 4.4 ("BTFL"), so the goggles
//      use the Betaflight font. It also answers MSP_STATUS (armed flag: DVR and power of DJI air units), MSP_RC,
//      MSP_ATTITUDE, MSP_ANALOG, MSP_BATTERY_STATE, MSP_RAW_GPS, MSP_COMP_GPS, MSP_ALTITUDE, MSP_NAME.
//    - Screen (10 Hz): satellites, ELRS power and LQ, latitude / longitude (5 decimals), heading, flight time,
//      battery voltage, cell voltage, estimated charge %, speed, height, warnings, roll / pitch, flight mode,
//      transition, home arrow and distance. No artificial horizon. Texts follow "lang".
//    - osd_ch: free switch channel (6..16, default 8, 0 = none) to hide the OSD in flight: low = on, high = hidden.
//      The low battery warning stays visible; without radio link the full OSD is shown.
//    - Switch channels mode_ch (default 6), transition_ch (7) and osd_ch (8) must differ: "set" answers with a
//      warning line; at start-up an osd_ch on the channel of another switch is set to 0 (no OSD switch).
//    - CRSF link statistics: the uplink transmit power is read as well (crsfTxPow).
//    - Status: "status" shows whether the air unit asks (requests per second); live stream line TO.
//    - Flight code identical to v0.37.
//
//  Since v0.37: quad plane VTOL (airplane with Quad X for hover), fifth motor output.
//    - fw_frame_type 4 "Flugzeug (Quad-VTOL)" and 5 "Flugzeug V-Tail (Quad-VTOL)": forward motor M5 on pin 23
//      (A9, own timer FlexPWM4.1, so any esc_proto works), S1/S2 ailerons left/right, S3 elevator, S4 rudder
//      (V-tail: S3/S4 ruddervators left/right). Hover with frame_type Quad X on M1..M4, transition_angle 0.
//      In forward flight M1..M4 stop, in hover M5 stops; in between both are blended with the fader.
//    - Pin 23 is only driven while the active forward flight table uses M5 (VTOL on); otherwise it stays an input
//      (planned current sensor). Motor test "mtest 5", ESC calibration, DShot, telemetry (last field of the T line)
//      and the flight log (RCOU.M5) include M5 when it is used.
//
//  Since v0.36: language of the configurator and the flight reports.
//    - Parameter lang (0 = German, 1 = English), appended at the end of the parameter table, EEPROM contents are
//      kept. Chosen in the configurator (box top right); the configurator reloads its page in that language.
//    - Command "lang <0|1>": sets the language and stores ONLY this value in the EEPROM (all other stored
//      parameters stay as they are, unsaved changes are not written). Disarmed only. Reply OK,lang,<n>.
//    - Flight code identical to v0.35.
//
//  Since v0.35: separate trims, rates and an optional forced RATE mode for forward flight (VTOL / airplane).
//    - trim_hv_roll / trim_hv_pitch (degrees): attitude trim of the ANGLE mode in hover, + = like stick right /
//      stick forward (nose down). Fades out with the transition fader (60 % fader = 40 % of the trim).
//    - trim_fw_roll / trim_fw_pitch (% output): trim of the forward flight controller, added to its output like
//      a servo trim, + = like stick right / stick forward. Fades in with the fader (mixer share of forward flight),
//      so the I term no longer has to hold a constant elevator deflection.
//    - fw_maxdeg_roll_rate / fw_maxdeg_pitch_rate / fw_maxdeg_yaw_rate (deg/s): stick rates of the RATE mode in
//      forward flight. Blended with the fader from the hover rates (maxdeg_rp_rate, maxdeg_yaw_rate).
//    - fw_force_rate: 1 = RATE mode in full forward flight (fader >= 98 %) even with the mode switch on ANGLE;
//      hover and partial positions keep the switch position. Airplane (hover off): always RATE.
//
//  Since v0.34: new wov FC logo in the configurator (wovFC34_ESP32). Flight code identical to v0.33.
//
//  Since v0.33: GPS and more flight statistics (needs wovFC35_ESP32 for the matching configurator page and report).
//    GPS (u-blox M8/M10, no compass yet) on Serial3: GPS TX -> pin 15 (RX3), GPS RX <- pin 14 (TX3), 5 V, GND.
//    Parameter gps_en (default 1). Baud rate is found automatically, the module is switched to UBX NAV-PVT 10 Hz
//    (RAM only); NMEA (GGA/RMC) is used if that does not work. Command "gps" shows the status. Section 11e.
//    Home = position at arming (3D fix, >= 5 satellites), otherwise the first such fix in flight.
//    Live stream: extra line TG (fix, satellites, speed, distance/height from home, CRSF LQ/RSSI).
//    Flight log: records GPS (Lat/Lng as in ArduPilot, so map views of log tools work) and RSSI (CRSF LQ/RSSI).
//    CRSF telemetry: GPS frame (0x02) with a fix: position, speed, course, altitude, satellites on the radio.
//    CRSF link statistics from the receiver (frame 0x14): LQ and RSSI.
//    Statistics (lines FX, FG, FGT, FE after the transitions): max. acceleration with time, battery at rest vs.
//    under load (voltage sag), lowest LQ / weakest RSSI, GPS (max. speed, max. distance, path, max. height, satellites,
//    flight path for the map sketch, up to 300 points) and an event list (last 40: arm/disarm, mode, Air Mode,
//    transitions, link lost/back, weak link, low battery, GPS fix/lost, home, shocks above 4 g).
//    Sustained full stick per axis (FX, at the end): where the rate settles when the stick is held at the stop for
//    more than 0.3 s. The reports use it so the step response tips do not suggest more feedforward when the
//    rate already overshoots on long holds.
//    Date and time from the GPS: unless the configurator has set the clock, the FC takes over the GPS time
//    (UTC) once per power-up, with the time zone from time_zone / time_dst (EU summer time). Flights already
//    running get their arm time afterwards. FD has the time source as a new last field.
//    GPS log record now in the ArduPilot layout (GMS, GWk, HDop, Alt in cm, U): plot.ardupilot.org stayed empty
//    with the own layout; the declared record length now also counts "L" fields. New MODE and EV records as in
//    ArduPilot (the UAV Log Viewer draws the GPS trajectory per flight mode).
//    Servos always active: also when disarmed they follow sticks and stabilisation (without I term), so the
//    direction of each servo can be checked during setup; motors stay off.
//    ESC throttle calibration for PWM / OneShot125 (command "esccal", button in the configurator, tab "Test"):
//    live (FC on USB, battery unplugged: FC sends maximum, battery is detected on pin 22, after the hold time
//    or the button the FC sends minimum) or at the next power-up (flag in EEPROM, FC on the flight battery).
//    Arming is blocked meanwhile; without renewal from the configurator the FC drops to minimum after 1.5 s.
//    RGB LED strip (WS2812B / SK6812, as for Betaflight) on pin 16 (RX4 of the log UART, unused): status colours
//    (battery warning, radio link, IMU error, ESC calibration, ready / arming blocked, ANGLE / RATE, transition).
//    Parameters led_count (0 = off, 1..16 LEDs, all show the same colour) and led_bright (%). Section 12b.
//    Vehicle type from two switches: fw_en (forward flight, renamed from vtol_en) and hover_en (new, default on).
//    hover only = multicopter, both = VTOL (as before), fw_en only = AIRPLANE: the forward flight controller and mixer
//    run alone (fader fixed at forward flight, no tilt: the IMU level is the airplane attitude), arming without
//    the transition switch. Both off counts as multicopter.
//    mode_ch: channel of the ANGLE/RATE switch, freely selectable 6..16 (default 6 as before); transition_ch now
//    also from channel 6. log_mode default "on arming" (1).
//    Forward flight mixers 2 "Flugzeug" (ailerons, elevator, rudder) and 3 "Flugzeug V-Tail"; new defaults:
//    esc_proto OneShot125, rx_proto CRSF, gps_en off, fw_en on, hover_en off (= airplane), fw_frame_type Flugzeug
//    (led_count 0). Hover layouts 3 "Tricopter (Heckmotor kippbar)" and 4 "Tricopter (Frontmotoren kippbar)",
//    tilt servos on S3/S4 (S1/S2 stay free for the elevons). Forward flight table 0 is now just "Nurfluegler".
//    Motor tilt in the transition (tilting_motors = 1): tilt servos of the hover layout (tiltMask) go from 0 %
//    (motor vertical, hover) to +100 % (horizontal, forward flight) with the fader; the hover yaw deflection is
//    added on top and fades out with the hover share.
//    Transition also while disarmed: the fader follows the transition switch over transition_time, so the servos
//    show the forward flight control (and the live horizon the attitude in the forward flight frame) on the bench
//    before the first flight. Arming still needs the switch in hover; the fader is set to hover on arming.
//    Not counted in the transition statistics (armed only).
//    Renamed for clarity: rate_rp -> maxdeg_rp_rate (RATE mode), angle_maxrate -> maxdeg_rp_angle (ANGLE mode),
//    rate_yaw -> maxdeg_yaw_rate (both modes).
//    The old names are still accepted by "set" (backup files from older versions).
//  Since v0.32: Air Mode (needs wovFC32_ESP32 or newer).
//    Parameter air_mode (default 1 = on, appended at the end of the parameter table, EEPROM contents are kept).
//    Before, zero throttle in flight meant "on the ground": all motors at mot_idle, no control at all - a flip with
//    throttle cut tumbled uncontrolled (crash of the Rivus3, log00022). Now, once the throttle has been above 15 %
//    after arming, the controller keeps full authority at any throttle: the motor differences are kept, at zero
//    throttle the motors are raised from mot_idle as far as the controller needs (if the differences do not fit
//    between mot_idle and 100 %, they are scaled down evenly). The I term is held (not integrated) at zero throttle.
//    Ends at disarm. On the ground after landing: disarm right away (the controller stays active and may twitch the
//    motors). Log message "Air Mode aktiv".
//    Statistics: new line FD (uptime, armed time of the last flight, armed/disarmed at, offset to UTC), so the PDF
//    export of the configurator shows the same header as the flight report on the SD card.
//  Since v0.31: CRSF telemetry to the radio (needs wovFC31_ESP32 or newer).
//    With rx_proto = CRSF and rx_telem = 1 (default) the FC sends battery (0x08), attitude (0x1E) and flight
//    mode (0x21) to the receiver, which passes them down to the radio. Wiring: receiver TX -> pin 21 (RX5),
//    receiver RX <- pin 20 (TX5). Pin 22 is no UART pin and stays the voltage divider input.
//    On the radio (EdgeTX): Telemetry -> "Discover new sensors": RxBt, Bat%, Ptch, Roll, Yaw, FM.
//    Flight mode text: "ANGLE" / "RATE", trailing "*" = disarmed (since v0.33 without " HOV" / " FF" and
//    "!BAT ", which were cut off on small radio displays; low voltage: alarm on RxBt in the radio). Details: section "CRSF telemetry" next to the receiver code.
//    New parameter rx_telem (appended at the end of the parameter table, EEPROM contents are kept).
//  Since v0.30: date/time and firmware update over WiFi (needs wovFC30_ESP32 or newer on the ESP32).
//    Date/time: when the configurator connects, it sends the time of the phone/laptop ("time <UTC seconds>
//    <offset to UTC in minutes>"). The FC sets the Teensy RTC (local time) and passes the time on to the ESP32
//    (line TM), so log files and flight reports get the real date. Without a coin cell on VBAT the time is lost
//    at power-off; then it is unknown until the next connection (a coin cell CR2032 on VBAT/GND keeps it).
//    Flight log: MSG "Datum: ..." at the start. Flight report: line RT with arm and disarm time.
//    "time" alone shows the current time.
//    Firmware update: "fwupdate <crc32> <bytes>" (sent by the ESP32, not typed by hand), see section 11d.
//    The new firmware (.hex) is collected in free flash, checked and only then copied over the old program.
//    Parameters in EEPROM are kept. Only possible when disarmed and with the arm switch off.
//  Since v0.29: battery voltage via a voltage divider on pin 22 (A8).
//    Divider: battery + -- R1 47k -- pin 22 -- R2 4k7 -- GND, plus 100 nF from pin 22 to GND (ratio 1:11,
//    6S = 25.2 V -> 2.29 V at the pin; never more than 3.3 V on the pin!).
//    Parameters: bat_div (divider ratio (R1+R2)/R2, for calibration: new = old * multimeter / displayed),
//    bat_cells (0 = automatic at plug-in, else 1..8 cells), bat_warn (low voltage per cell in V, 0 = off).
//    Read at 50 Hz, smoothed (0.5 s). Below 2 V no battery is assumed (USB only).
//    Open pin (no divider fitted): once per second while disarmed the internal pulldown (about 100 kOhm) is
//    switched on for one reading. An open pin then drops to almost 0, a fitted divider only by about 4 %.
//    Open pin -> "no battery" instead of a random value (since v0.30).
//    Low voltage: armed and cell voltage below bat_warn for 2 s -> warning (live view, flight log MSG,
//    LED blinks fast while armed). Stays until disarm.
//    Live stream: three new fields at the end (voltage, cells, warning). Flight log: record BAT at 10 Hz
//    (Volt, VoltCell, Cells). Statistics/report: min/max voltage while armed, min cell voltage, time below bat_warn.
//  Since v0.28: the flight report contains ALL parameters (one RP line each, in EEPROM order); the ESP32
//    (wovFC28_ESP32) prints them on the last page of the PDF.
//  Since v0.27: flight report at disarm (parameter log_report, 0 = off, 1 = on, default on).
//    When the FC is disarmed after at least 3 s armed, it sends a report to the ESP32 (command link Serial1):
//      R,<firmware>,<hover mixer>,<forward flight mixer or ->,<vtol>,<uptime s>,<armed s this flight>,<name>
//      RP,<parameter>,<value>     all parameters (since v0.28)
//      then the complete statistics as for "statsraw" (FS, FN, FT, FP, FR, FV, FVE ... "OK,stats").
//    The ESP32 (wovFC27_ESP32) turns it into a PDF on the SD card (/logs/logNNNNN.pdf, same number as the
//    flight log of this flight). Statistics are counted since power-up (or since "statsreset").
//  Since v0.26: live stream (T line) also sends the receiver channel of the transition (transition_ch) in us
//    as the last field, for the RC display of the configurator.
//  Since v0.25: transition statistics (statistics tab of the configurator, "stats" in the serial monitor).
//    Every movement of the transition fader by at least 5 % counts as a transition (forward = towards forward
//    flight, back = towards hover). A pause of up to 0.25 s does not split a movement (potentiometer).
//    Per transition (the last 16 are kept): start time, duration of the fader movement, fader and commanded tilt
//    at start/end, pitch of the vehicle (hover reference) at start, at the end of the fader movement and after
//    settling, max. deviation pitch/roll from the angle mode setpoint (control frame) from the start until settled,
//    throttle min/max, settling time (after the fader stopped: within +-5 deg pitch and +-10 deg roll for 0.3 s).
//    Totals: count forward/back, complete ones (0 <-> 100 %) with average duration, ended in a partly tilted
//    position, aborted by disarming, time in forward flight and partly tilted, max. deviations, max. settling time.
//    "statsraw": lines FV (totals) and FVE (one per stored transition) before "OK,stats".
//    Flight log: one MSG per transition, e.g. "Trans vor 0-100% 3.0s Pitch 0>88 Abw 6.1/3.2".
//  Since v0.24: yaw in forward flight by thrust difference (thrust vectoring), parameter fw_yaw_mot 0..0.5.
//    Limits the motor yaw share of the forward flight table: each motor gets at most +-fw_yaw_mot of differential
//    thrust from the forward flight yaw controller (0 = off). Acts on all motor rows with a yaw weight in the
//    forward flight tables (bicopter: left/right motor, tandem: left/right pairs). Control surfaces are not limited.
//    Forward flight table 0 renamed to "Bicopter-Tailsitter / Nurfluegler 2 Elevons" (same table as before).
//    Note on the fader: throttle low only keeps the fader in hover while it IS in hover (start from the ground).
//    Once the fader has left hover, throttle has no influence: cutting throttle in forward flight (gliding) keeps
//    forward flight as long as the transition switch says so.
//  Since v0.23: own rate PID set for forward flight.
//    Two rate controllers run side by side while VTOL is on:
//      - hover PIDs (roll_p ... yaw_ff) in the vehicle frame (hover attitude), they drive the hover mixer (frame_type)
//      - forward flight PIDs (fw_roll_p ... fw_yaw_ff) in the AIRPLANE frame (vehicle frame pitched forward by
//        transition_angle), they drive the forward flight mixer (fw_frame_type)
//    Both get the same pilot setpoint (control frame), each rotated into its own frame. The fader trPos blends the
//    two mixer outputs: (1 - trPos) * hover + trPos * forward flight. At trPos = 1 (= transition_angle, e.g. 45 or 90
//    deg) roll/pitch/yaw are purely airplane roll/pitch/yaw, independent of the transition angle.
//    Integrators of a controller with a share below 2 % are held at zero (no wind-up while it is faded out).
//    fw_lim_out: output limit of the forward flight PIDs (replaces fw_gain of v0.22, same EEPROM slot).
//    fw_rev_roll / fw_rev_pitch / fw_rev_yaw: reverse the forward flight controller per axis (mot_yawsign
//    and rev_* only act on hover and sticks).
//    New forward flight table 1: tandem wing (canard with large area): ailerons on the main wing, elevator on the
//    canard, four fixed motors only give thrust (no stabilisation in forward flight). Hover with Quad X.
//    Flight log: FWPR / FWPP / FWPY (like PIDR/PIDP/PIDY) for the forward flight controller.
//    EEPROM: a stored value outside its range now only resets that one parameter to its default
//    (before: the whole stored block was rejected).
//  Since v0.22: VTOL transition between hover and forward flight (and back), parameter fw_en (up to v0.32 vtol_en).
//    wovFC is not an autopilot: the sticks stay active during the whole transition and the stabilisation never stops.
//    Transition input: any receiver channel (transition_ch, default 7). 1000 us = hover, 2000 us = forward flight,
//      1500 us = transition_mid (0..1). A 2-position switch, a 3-position switch with a partly tilted middle
//      position (e.g. transition_mid 0.667 with transition_angle 90 = 60 deg) or a potentiometer all work.
//    Transition fader: the transition position trPos (0 = hover, 1 = forward flight) follows the input with
//      a limited speed; one full transition takes transition_time seconds. Any position in between can be held.
//    transition_angle: the vehicle is pitched forward by trPos * transition_angle (tailsitter: 90 deg).
//      The controller works in a "control frame" = vehicle frame rotated back by this angle about the pitch axis
//      (quaternion, no gimbal lock). Angle mode keeps the control frame level, so the vehicle pitches over by
//      itself while the fader moves; the fader speed is added as pitch feedforward (also in rate mode).
//      Roll and yaw are blended and swapped continuously: the roll stick acts on the hover roll axis with cos(angle)
//      and on the hover yaw axis with sin(angle); the yaw stick the other way round. At 90 deg the roll stick is
//      airplane roll (elevons in opposite directions on the bicopter), the yaw stick airplane yaw (thrust difference).
//      The rate PIDs keep working in the vehicle frame (= per actuator group), so the hover tuning stays valid.
//    fw_frame_type: forward flight mixer (section 1c), blended with the hover mixer (frame_type) by trPos.
//      Forward flight tables are written in the airplane frame (roll = about the flight direction).
//      0 = flying wing with 2 elevons. On the bicopter tailsitter with transition_angle 90 it gives exactly the
//      same output assignment as the hover table; more types follow.
//    tilting_motors: 1 = motors are tilted by servos (e.g. tricopter). Tilt servos (tiltMask of the hover layout or
//      of the forward flight table) run from 0 % (vertical, hover) to +100 % (horizontal, forward flight) with
//      trPos (since v0.33; before -100 % .. +100 %). Motors missing in a table fade out and stop.
//      transition_angle may then be 0: the transition still runs (blend of the mixers, tilt servos).
//    fw_gain (replaced in v0.23 by its own forward flight PID set): gain of the forward flight part. Reduce if the vehicle
//      oscillates in fast forward flight (more airflow over the control surfaces).
//    Safety: arming only with the transition input at hover. On the ground (armed, throttle low) the fader stays
//      in hover. Disarming resets to hover. In forward flight (trPos > 0.5) the controller keeps working at low
//      throttle (gliding).
//    Live stream: three new fields at the end (transition input, position, angle). Flight log: record TRAN.
//    "mixinfo" also lists the forward flight tables (lines XF and XFO).
//  Since v0.21: flight log on SD card (Adafruit 4682 on the ESP32 bridge), ArduPilot DataFlash format (.bin).
//    The FC sends binary log records on Serial4 TX (pin 17, 1 Mbaud) to the ESP32, which writes them to the card.
//    Parameter log_mode: 0 = off (default), 1 = while armed, 2 = always (for bench tests).
//    Parameter log_rate: records per second (10..200 Hz, default 100).
//    Logged: ATT (attitude), RATE (setpoint/actual/output per axis), PIDR/PIDP/PIDY (target, actual, error, P, I, D, FF),
//    IMU (gyro and acceleration, vehicle frame), RCIN (channels 1-6), RCOU (motors and servos), STAT (armed, mode,
//    link, throttle, loop time, dropped records), NTCH (dynamic notch), PARM (all parameters at the start), MSG.
//    Opens in UAV Log Viewer (plot.ardupilot.org), Mission Planner and PlotJuggler.
//  Since v0.20: vehicle name "name_drone" (text, max. 12 characters, no commas). Set with "set name_drone <text>"
//    (spaces allowed, empty = no name), stored with "save" in its own EEPROM block (address 1040, does not touch
//    the parameter block). Shown by the configurator next to the logo and in the flight report.
//    Output as a text line "N,name_drone,<text>" (in "pdump" before "OK,dump" and with "get name_drone").
//  Since v0.19: "pdump" sends the parameter list in portions (one line per control loop and port, only when
//    there is room in the send buffer), like the spectrum lines. Before, all 70 lines were written at once;
//    over WiFi, when the buffer was already filled by live data or flight statistics, the last lines
//    (roll_ff, pitch_ff, yaw_ff) could be dropped, and the configurator then showed "–" for them.
//  Since v0.18: feedforward per axis (roll_ff, pitch_ff, yaw_ff): output += FF * setpoint rate. Covers e.g. the
//      drag when yawing without an error having to build up first. Default 0 = same behaviour as v0.17.
//      Flight statistics: time during which the PID output of each axis sat at its limit (lim_out_rp / lim_out_yaw).
//      Step response FFT split into half steps (lower peak loop time).
//  Since v0.17: PID analysis in the flight statistics.
//      Step response per axis: in flight, setpoint rate (stick or angle controller) and actual rate (gyro)
//      are compared in 1024 ms windows (cross spectrum, only windows with clear stick movement). This yields
//      the average response to a stick step (0..300 ms): rise, overshoot, ringing, final value.
//      Tracking error per axis (RMS setpoint - actual), overall and during manoeuvres.
//      Gyro spectrum now starts at 7.8 Hz (PID oscillations, propwash visible).
//      Load spread out: notch analysis, spectrum and step response run in different control loops.
//  Since v0.16: gyro spectrum in the flight statistics. In flight the spectrum 47..453 Hz is averaged per sensor axis
//      (53 bins of 7.8 Hz), twice: before all filters (raw signal) and after the gyro filter chain.
//      Shows where the motor vibration is, how strong it is and how much the filters remove.
//      Output with "statsraw" (FP lines, sent in portions) and a summary with "stats".
//  Since v0.15: flight statistics. Recorded while armed (flight = armed and throttle above idle):
//      flight time, max throttle, max motor values, time in motor saturation, link losses, max rates and tilt,
//      max loop time and min/mean/max of the dynamic notch frequencies per axis.
//      The values are kept after disarming until the battery is unplugged or "stats reset" is sent.
//      Query: "stats" (readable, serial monitor) or "statsraw" (for the configurator).
//  Since v0.14: table mixer. Every layout is a table (section 1b "MIXER DEFINITIONS"):
//      per output (M1..M4, S1..S4) weights for throttle, roll, pitch and yaw. Quad X and bicopter are fixed tables
//      (flight behaviour unchanged), frame_type = 2 uses the table MIX_CUSTOM, which you can edit freely in the code
//      (then recompile). The configurator reads all tables with the command "mixinfo" and shows the assignment.
//      Also: planned pin assignment for GPS, OpenLog, OSD/MAVLink and current/voltage noted in the header.
//  Since v0.13: servo pins in consecutive order: S1 = 6, S2 = 7, S3 = 8, S4 = 9.
//      Bicopter tailsitter: left elevon = S1 (pin 6), right elevon = S2 (pin 7).
//      Quad X: S1..S4 (pins 6..9) stay reserved for the four flaps of the future VTOL.
//  Since v0.12: layout selectable via parameter frame_type (disarmed only):
//      0 = Quad X (as before)
//      1 = bicopter tailsitter, hover only (no transition yet):
//              Roll  = thrust difference of the two motors
//              Pitch = both elevons in the same direction
//              Yaw   = elevons in opposite directions
//              Pins: M1 left motor = 2, M2 right motor = 3, S1 left elevon = 6, S2 right elevon = 7 (from v0.13)
//              (M3/M4 on pin 4/5 get zero throttle, S3/S4 on pin 8/9 stay centred)
//              Left/right/front refer to the hover attitude (vehicle frame from imu_pitch/imu_roll/imu_yaw).
//              Elevon positive = trailing edge points to the hover front side (+X). Direction per servo with sv1_rev/sv2_rev,
//              yaw direction with mot_yawsign. Deflection strength with bi_elvgain.
//              The elevons follow the controller as soon as armed (also at zero throttle, for bench checks).
//  Since v0.11: extended filter chain (all via parameters, default = same behaviour as v0.10):
//      Gyro:   lowpass 1 selectable (PT1/PT2/PT3/biquad, flt_gyro, flt_gyro_type) + lowpass 2 (PT1, flt_gyro2)
//                      + 2 static notch filters (ntc_g1hz/ntc_g1cut, ntc_g2hz/ntc_g2cut)
//                      + dynamic notch: frequency analysis (DFT, 128 samples) finds the vibration peaks
//                          and places up to 3 notch filters per axis on them automatically (dyn_count, dyn_min, dyn_max, dyn_q)
//      D term: lowpass 1 selectable (flt_dterm, flt_dterm_type) + lowpass 2 (PT1, flt_dterm2) + notch (ntc_dhz/ntc_dcut)
//      Yaw:    lowpass on the P term (flt_yaw)
//      A value of 0 disables an additional filter. The detected notch frequencies are included in the live stream.
//  Since v0.10: new motor order (spin directions as Betaflight default):
//  M1 front left CW, M2 front right CCW, M3 rear left CCW, M4 rear right CW. Mixer adjusted.
//  Since v0.33: DShot300 (esc_proto = 3) for ESCs that do not decode DShot600 reliably.
//  Since v0.9: DShot600 as esc_proto = 2 (digital, no ESC calibration needed, throttle 0 = motor safely off).
//  Sent every control loop (1 kHz). The ESCs also get zero frames during IMU/level calibration.
//  Since v0.8: ESC protocol as parameter esc_proto (0 = standard PWM 400 Hz, 1000..2000 us = default,
//  1 = OneShot125 2 kHz, 125..250 us). Change only while disarmed; then restart the ESCs (battery off/on),
//  because they only detect the protocol at power-up.
//  Since v0.7: "dump" only prints "name = value" (readable in the serial monitor). The configurator fetches
//  value, min, max and default with the new command "pdump".
//  Since v0.6: 8 outputs = 4 motors (M1..M4) + 4 servos/flaps (S1..S4) for the future VTOL.
//  Servos: pins 6, 7, 8, 9 (up to v0.12: 6, 9, 7, 8); frequency (sv_hz), centre, travel and reverse per servo as parameters (groups sv1..sv4).
//  For now the servos are not moved by the controller (centre); "stest" lets you check each servo on the bench.
//  Since v0.5: second command port for an ESP32 (XIAO ESP32C3) as WiFi bridge.
//  The ESP32 is connected to Serial1 (pin 0 = RX1, pin 1 = TX1, 460800 baud) and speaks
//  the same text protocol as USB. USB and ESP32 work at the same time.
//  Parameter wifi_armoff: 1 = ESP32 WiFi is switched off when arming (default),
//  0 = WiFi stays on in flight as well (only for careful testing of interference with ELRS 2.4 GHz).
//  For this the FC sends the ESP32 the line "W,1" (WiFi allowed) / "W,0" (off) every 250 ms.
//  Since v0.4: level calibration (command "level" or button in the configurator):
//  compensates a tilted IMU mounting and small sensor errors.
//  Since v0.3: receiver protocol selectable (rx_proto: 0 = SBUS, 1 = CRSF).
//  Since v0.2: change parameters via USB and store them in EEPROM.
//  Flight behaviour is unchanged.
//
//  Arduino IDE: the board decides the hardware variant (section 0, "HARDWARE VARIANT"):
//    Teensy 4.0:  Board = Teensy 4.0, CPU Speed = 600 MHz, USB Type = Serial
//    ESP32 #1:    Board = Waveshare ESP32-S3-Zero (Arduino ESP32 core 3.x), USB CDC On Boot = Enabled
//  No external libraries needed (Wire, EEPROM and Update come with Teensyduino / the ESP32 core).
//
//  >>> FOR ALL BENCH TESTS: REMOVE THE PROPELLERS <<<
//
//  Vehicle coordinate system:  X = forward, Y = left, Z = up
//      Roll  positive = right side down
//      Pitch positive = nose down
//      Yaw   positive = counter-clockwise rotation (seen from above)
//
//  Motors (top view, front = up):
//
//          M1 (CW)    M2 (CCW)        Pins: see "PIN ASSIGNMENT OVERVIEW" below (Teensy and ESP32)
//                      X   X
//                        XXX
//                      X   X
//          M3 (CCW)   M4 (CW)
//
//  Channel map (AETR): 1 roll, 2 pitch, 3 throttle, 4 yaw,
//                                            5 arm switch (high = armed),
//                                            6 mode (low = angle, high = rate)
//                                            7 transition (VTOL, channel selectable with transition_ch)
//
//  PIN ASSIGNMENT OVERVIEW, TEENSY 4.0 (used / planned):
//      Pin 0/1    Serial1   ESP32 WiFi bridge                          used
//      Pin 2..5   M1..M4    motors (DShot600/PWM/OneShot125)           used
//      Pin 6..9   S1..S4    servos/flaps                               used
//      Pin 13     LED                                                  used
//      Pin 14/15  Serial3   GPS (u-blox, UBX/NMEA)     TX3 = 14 -> GPS RX, RX3 = 15 <- GPS TX   used
//      Pin 16/17  Serial4   flight log to ESP32 (.bin) TX4 = 17 -> ESP32 log RX   used
//      Pin 16     LED strip WS2812B / SK6812 data (DI), since v0.33 (RX4 is not needed)  used
//      Pin 18/19  I2C       MPU6050 (+ barometer on the same bus)      used / planned
//      Pin 20/21  Serial5   receiver: RX5 = 21 <- receiver TX, TX5 = 20 -> receiver RX (CRSF telemetry)   used
//      Pin 22     A8        battery voltage (voltage divider)          used (NOT a UART pin: no telemetry here)
//      Pin 23     A9        M5 forward motor of the quad plane (fw_frame_type 4/5, since v0.37), else free
//      Pad 28/29  Serial7   FPV OSD, MSP DisplayPort (osd_en, since v0.38)  RX7 = 28 <- air unit TX, TX7 = 29 -> air unit RX  used
//      Pad 24     A10       current sensor output (cur_en, since v0.43, max. 3.3 V at the pin!)     used
//      Pad 25     A11       spare (solder pad underneath)
//      Pins 7/8 are also Serial2 -> not usable as UART because the servos are connected there.
//    Bridge ESP32: Teensy pin 1 (TX1) -> ESP32 RX (D7),  Teensy pin 0 (RX1) <- ESP32 TX (D6),  GND to GND
//
//  PIN ASSIGNMENT OVERVIEW, ESP32 #1 = Waveshare ESP32-S3-Zero on the carrier board (board v1.0, all GPIO numbers).
//  Chosen so that the carrier board (56 x 32 mm, 2 layers) can be routed cleanly; see wovFC_Verkabelung_v1.0.pdf.
//    Castellated pins, left column (to the 2x12 header / divider):
//      GPIO1      ADC1      battery voltage (divider 47k/4.7k from BAT+, max. 3.1 V at the pin!)  used
//      GPIO2      ADC1      current sensor output (cur_en, since v0.43), 2x12 header             used
//      GPIO3      UART2 RX  <- GPS TX (2x12 header)                                            used
//      GPIO4      UART2 TX  -> GPS RX                                                          used
//      GPIO5      UART1 RX  <- receiver TX (CRSF/SBUS)                                         used
//      GPIO6      UART1 TX  -> receiver RX (CRSF telemetry)                                    used
//    Castellated pins, right column:
//      GPIO43 (TX) SPI link CS   -> ESP32 #2 GPIO44         (crossed: no ROM-log contention)   used
//      GPIO44 (RX) SPI link RDY  <- ESP32 #2 GPIO43                                           used
//      GPIO13     I2C SCL   MPU6050 (GY-521)                                                    used
//      GPIO12/11/10 SPI link SCLK / MOSI / MISO, straight across to ESP32 #2 GPIO1/2/3         used
//      GPIO9      M5        forward motor of the quad plane (fw_frame_type 4/5)                used
//      GPIO8      M2        motor 2                                                            used
//      GPIO7      M4        motor 4                                                            used
//    Solder pads on the underside (soldered by hand through oversized vias of the carrier board):
//      GPIO42 S4, GPIO41 I2C SDA, GPIO40 S3, GPIO39 S2, GPIO38 S1 (servos: MCPWM)              used
//      GPIO18 M3, GPIO17 M1 (motors)                                                           used
//      GPIO45               strapping pin (flash voltage), no via, keep free
//    All motor pins are below 32 (DShot writes them with one register access).
//    Not used: GPIO14..16 (pads on the TOP side). No LED strip, no spare UART on this hardware.
//    On the board: GPIO21 = RGB LED (status, blue), BOOT button = GPIO0, USB-C = native USB (command port 0).
//    WiFi of ESP32 #1 stays off. 5 V for both ESP32 from the BEC; GND of both ESP32 connected.
//
//    Link ESP32 #1 <-> ESP32 #2 (SPI, ESP32 #1 = master, mode 0, 8 MHz): CS, SCLK, MOSI, MISO, RDY, GND.
//      Wires as short as possible (same carrier board). Protocol: section 3b.
//
//  Commands via USB or ESP32 (one line each, Enter to send):
//      help                  list of commands
//      dump                  show all parameters with current value (name = value)
//      pdump                 all parameters with value, min, max, default (for the configurator)
//      get <name>            show one parameter
//      set <name> <value>    change a parameter (only when not armed)
//      set name_drone <text> vehicle name, max. 12 characters (empty = no name)
//      save                  store all parameters permanently in EEPROM
//      lang <0|1>            language of configurator and flight report (0 de, 1 en), stores only this value
//      load                  reload stored parameters
//      defaults              load default values (make permanent with "save")
//      calib                 recalibrate the IMU (keep the vehicle still)
//      level                 level calibration (hold the vehicle still in its target attitude), stores roll/pitch trim
//      level reset           set level trim to 0
//      curcal                zero point of the current sensor (battery in, motors off), stores cur_offset (since v0.43)
//      imuacc                averaged acceleration in the sensor frame (0.5 s, hold still), for the automatic
//                            detection of the IMU mounting in the configurator (since v0.43)
//      stream <0|1|2>        live data: 0 off, 1 for configurator, 2 readable
//      status                print one status line
//      mtest <1-4> <0-30>    motor test in percent (disarmed only, only WITHOUT propellers)
//      stest <1-4> <-100..100>  servo test in percent (disarmed only, runs for 1 s only)
//      esccal start [s] | keep | low | stop | boot [s] | bootcancel   ESC throttle calibration, PWM / OneShot125 only,
//                            WITHOUT propellers (since v0.33, details in section 11f)
//      ver                   version
//      gps                   GPS status (module, fix, satellites, position, home)
//      gpstest               3 s GPS test: data on GPS RX, protocol, 1 Hz / 10 Hz, fix and satellites, satellites received
//                            per system with signal strength (also before the fix), GPS TX (since v0.33)
//      time [<utc> <tz>]     show the time, or set it (UTC seconds since 1970, offset to UTC in minutes)
//      fwupdate <crc> <len>  firmware update over the command link (from the ESP32, see section 11d)
// =====================================================================

// =====================================================================
// 0. HARDWARE VARIANT (since v0.41): follows from the board selected in the Arduino IDE
// =====================================================================
//   Teensy 4.0                    -> WOVFC_TEENSY = 1   (FC on the Teensy, bridge ESP32-S3 on Serial1 / Serial4)
//   Waveshare ESP32-S3-Zero       -> WOVFC_TEENSY = 0   (ESP32 #1, bridge ESP32 #2 on the SPI link)
// All hardware-dependent code is marked "#if WOVFC_TEENSY ... #else ... #endif"; everything else is shared.
#if defined(__IMXRT1062__) || defined(TEENSYDUINO) || defined(ARDUINO_TEENSY40) || defined(ARDUINO_TEENSY41)
#define WOVFC_TEENSY 1
#define HW_NAME "Teensy 4.0"
#elif defined(ARDUINO_ARCH_ESP32)
#define WOVFC_TEENSY 0
#define HW_NAME "ESP32-S3"
#else
#error "wovFC: select the board Teensy 4.0 or Waveshare ESP32-S3-Zero in the Arduino IDE"
#endif

#include <Wire.h>
#include <EEPROM.h>
#if !WOVFC_TEENSY
#include <Update.h>
#endif
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>
#if !WOVFC_TEENSY
#include "driver/spi_master.h"
#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "wovFC43_FC on an ESP32 needs an ESP32-S3: board Waveshare ESP32-S3-Zero"
#endif
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "wovFC43_FC needs the Arduino ESP32 core 3.x (Boards Manager: esp32 by Espressif Systems)"
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Arduino IDE: Tools > USB CDC On Boot > Enabled (the configurator talks to the native USB port)"
#endif
#endif

// ---- Small differences of the two platforms, used by the shared code ----
#if WOVFC_TEENSY
#ifndef IRAM_ATTR
#define IRAM_ATTR                                // Teensy: code runs from the ITCM RAM anyway
#endif
#define eeWrite(a, v) EEPROM.update((a), (v))   // writes only changed bytes
#define eeCommit()                               // nothing to do: the Teensy EEPROM writes directly
#define PIN_LBL         "Pin "                   // pin names in messages
#define RCV_TX_TXT      "Pin 20 (TX5)"
#define GPS_RX_TXT      "Pin 15 (RX3)"
#define GPS_RX_PIN_TXT  "Pin 15"
#define GPS_TX_TXT      "Pin 14 (TX3)"
#define GPS_PINS_TXT    "Pin 14/15"
#else
#define eeWrite(a, v) EEPROM.write((a), (v))    // RAM copy; eeCommit() writes it into the flash
#define eeCommit() EEPROM.commit()
#define PIN_LBL         "GPIO"
#define RCV_TX_TXT      "GPIO6 (TX)"
#define GPS_RX_TXT      "GPIO3 (GPS RX)"
#define GPS_RX_PIN_TXT  "GPIO3"
#define GPS_TX_TXT      "GPIO4 (GPS TX)"
#define GPS_PINS_TXT    "GPIO3/4"
#endif

// ---------------------------------------------------------------------
// FILTER TYPES
// Must come before the first function: the Arduino IDE inserts automatically generated
// function declarations at this point, and those already need the types.
// ---------------------------------------------------------------------
struct Pt1 { float k = 1.0f; float s = 0.0f; };          // PT1 lowpass

struct Biquad {                                          // Biquad, direct form 1 (stable with changing coefficients)
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
};

struct Lpf {                                             // Lowpass with selectable type (PT1/PT2/PT3/biquad)
  bool on = false;
  uint8_t type = 0;
  Pt1 p[3];
  Biquad bq;
};

struct Notch { bool on = false; Biquad bq; };            // static notch

// Flight statistics (since power-up or since "stats reset")
struct FlightStats {
  uint32_t armCount;
  float    armedS, flightS, satS;                // times in seconds
  float    thrMax;
  float    motMax[4];
  uint32_t linkLoss;
  float    gyroMax[3];                           // magnitude in deg/s (vehicle frame)
  float    angMax[2];                            // magnitude roll/pitch in degrees
  uint32_t loopMaxUs, overruns;
  float    dnMin[3][3], dnMax[3][3];             // dyn. notch per sensor axis and notch no.
  double   dnSum[3][3];
  uint32_t dnN[3][3];
  double   teAll[3], teMan[3], tsMan[3];         // sums (setpoint-actual)^2 overall / during manoeuvres, setpoint^2 during manoeuvres
  uint32_t tnAll, tnMan[3];                      // number of samples
  float    limS[3];                              // time with PID output at the limit per axis (s)
  float    vMin, vMax, cellMin;                  // battery while armed (0 = no value yet)
  // since v0.33
  float    accMax, accMaxT;                      // max. acceleration (g, magnitude) and when (armed seconds of that flight)
  uint32_t accMaxEp;                             // ... local time (0 = unknown)
  float    vRest;                                // battery at rest just before the first arming (V)
  float    vLoad;                                // lowest voltage with heavy load (motor average >= 50 %), 0 = none
  float    loadMax, vAtLoadMax;                  // highest motor average and the voltage at that moment
  uint8_t  lsSeen;                               // CRSF link statistics received while armed
  uint8_t  lqMin;                                // lowest link quality (%) while armed
  int16_t  rssiMin;                              // weakest RSSI (dBm) while armed
  uint32_t lqMinEp;                              // local time of the lowest LQ
  uint8_t  gSeen, gSatMin, gSatMax;              // GPS while armed: data seen, satellites min/max
  float    gSpdMax, gDistMax, gPath, gAltMax;    // max. ground speed (m/s), max. distance from home (m), path (m), max. height above home (m)
  uint32_t gSpdMaxEp, gDistMaxEp;                // local times of the maxima
  float    lowS;                                 // time below bat_warn while armed (s)
  float    hdS[3], hdSum[3];                     // sustained full stick (> 0.3 s): time (s) and integral of actual/setpoint
  // since v0.43: current sensor
  float    mahArm;                               // used while armed (mAh)
  float    curMax;                               // highest current while armed (A)
  float    curAs, curS;                          // current integral (A s) and time while armed (s), for the mean
};

// Mixer: one row per output (see section 1b)
struct MixRow {
  uint8_t out;              // OUT_M1..OUT_M4, OUT_M5 (motors) or OUT_S1..OUT_S4 (servos)
  float thr, roll, pitch, yaw;
  const char* label;        // description for the configurator (no commas)
};
struct MixerDef {
  const char* name;         // display name (no commas)
  const MixRow* rows;
  uint8_t count;
  bool servoGainBi;         // true: additionally multiply servo deflections by bi_elvgain
  uint8_t tiltMask;         // bit 0..3 = S1..S4 tilt motors (transition with tilting_motors = 1, since v0.33)
};
struct FwMixerDef {         // forward flight mixer (see section 1c), axes in the airplane frame
  const char* name;         // display name (no commas)
  const MixRow* rows;
  uint8_t count;
  bool servoGainBi;         // true: additionally multiply servo deflections by bi_elvgain
  uint8_t tiltMask;         // bit 0..3 = S1..S4 are motor tilt servos (only with tilting_motors = 1)
};

// =====================================================================
// 1. FIXED CONFIGURATION (changeable only by recompiling)
// =====================================================================

#define FW_VERSION "wovFC v0.43"

#if WOVFC_TEENSY
// ---- Second command port (ESP32 WiFi bridge) ----
#define ESP_SERIAL Serial1             // pin 0 = RX1, pin 1 = TX1
#define LOG_SERIAL Serial4             // pin 17 = TX4: flight log (binary) to the ESP32
const uint32_t LOG_BAUD = 1000000;
const uint32_t ESP_BAUD = 460800;

// ---- Pins ---------------------------------------------------------------
const int PIN_M1  = 2;    // front left,  spins clockwise (CW)
const int PIN_M2  = 3;    // front right, spins counter-clockwise (CCW)
const int PIN_M3  = 4;    // rear left,   spins counter-clockwise (CCW)
const int PIN_M4  = 5;    // rear right,  spins clockwise (CW)
// Servos/flaps. Pins 6+9 share a timer (FlexPWM2.2), as do 7+8 (FlexPWM1.3). All servos run at the same
// frequency (sv_hz). These pins are in different timer groups than the motors (2,3 / 4 / 5), so the frequencies don't interfere.
const int PIN_S1  = 6;    // Quad X: flap 1   | bicopter: left elevon
const int PIN_S2  = 7;    // Quad X: flap 2   | bicopter: right elevon
const int PIN_S3  = 8;    // Quad X: flap 3   | bicopter: unused (centre)
const int PIN_S4  = 9;    // Quad X: flap 4   | bicopter: unused (centre)
const int PIN_LED = 13;
const int PIN_LEDSTRIP = 16;  // WS2812B / SK6812 data line (DI); 5 V and GND from the BEC (since v0.33)
const int PIN_M5  = 23;   // A9: forward motor of the quad plane (fw_frame_type 4/5, since v0.37), own timer FlexPWM4.1
const int PIN_VBAT = 22;  // A8: battery voltage via voltage divider (max. 3.3 V at the pin!)
const int PIN_CURR = 24;  // A10 (pad underneath): analog current sensor, e.g. ACS72981 3.3 V (since v0.43)
const int PIN_SDA  = 18;  // I2C MPU6050 (Wire, fixed pins of the Teensy)
const int PIN_SCL  = 19;
#else
// ---- Second command port and flight log: both go over the SPI link to ESP32 #2 (section 3b) ----
#define ESP_SERIAL linkCfg             // text command link (was Serial1 on the Teensy)
#define LOG_SERIAL linkLog             // flight log, binary (was Serial4 on the Teensy)

// ---- Pins (Waveshare ESP32-S3-Zero, GPIO numbers) -------------------------------------------------------------
// Motors: all motor pins must be below 32 (DShot writes them with one register access).
const int PIN_M1  = 17;   // front left,  spins clockwise (CW)           (underside pad, via)
const int PIN_M2  = 8;    // front right, spins counter-clockwise (CCW)
const int PIN_M3  = 18;   // rear left,   spins counter-clockwise (CCW)  (underside pad, via)
const int PIN_M4  = 7;    // rear right,  spins clockwise (CW)
// Servos/flaps: MCPWM group 1, all at the same frequency (sv_hz). Solder pads on the underside.
const int PIN_S1  = 38;   // Quad X: flap 1   | bicopter: left elevon
const int PIN_S2  = 39;   // Quad X: flap 2   | bicopter: right elevon
const int PIN_S3  = 40;   // Quad X: flap 3   | bicopter: unused (centre)
const int PIN_S4  = 42;   // Quad X: flap 4   | bicopter: unused (centre)
const int PIN_LED = 21;       // RGB LED on the ESP32-S3-Zero (WS2812): status LED, shown in blue
const int PIN_LEDSTRIP = -1;  // LED strip: not available on the ESP32 carrier board (GPIO38 = servo S3)
const int PIN_M5  = 9;    // forward motor of the quad plane (fw_frame_type 4/5, since v0.37)
const int PIN_VBAT = 1;   // ADC1: battery voltage via voltage divider (max. 3.1 V at the pin!)
const int PIN_CURR = 2;   // ADC1: analog current sensor, e.g. ACS72981 3.3 V (since v0.43)
const int PIN_SDA  = 41;  // I2C MPU6050 (underside pad, via)
const int PIN_SCL  = 13;
const int PIN_RCV_RX = 5;     // UART1 RX <- receiver TX
const int PIN_RCV_TX = 6;     // UART1 TX -> receiver RX, CRSF telemetry
const int PIN_GPS_RX = 3;     // UART2 RX <- GPS TX
const int PIN_GPS_TX = 4;     // UART2 TX -> GPS RX
// No spare UART: GPIO41/42 are servos S1/S2 on the carrier board
const int PIN_LINK_CS   = 43; // SPI2 to ESP32 #2 (GPIO matrix). CS -> ESP32 #2 GPIO44 (TX/RX crossed: the ROM boot
                              // log on GPIO43 of each ESP32 only ever drives an input of the other one)
const int PIN_LINK_MOSI = 11; // -> ESP32 #2 GPIO2
const int PIN_LINK_SCLK = 12; // -> ESP32 #2 GPIO1
const int PIN_LINK_MISO = 10; // <- ESP32 #2 GPIO3
const int PIN_LINK_RDY  = 44; // input <- ESP32 #2 GPIO43: next frame ready (rising edge = go)
#endif

// =====================================================================
// 1b. MIXER DEFINITIONS
// =====================================================================
// Each row: { output, throttle, roll, pitch, yaw, "description" }
//
//     Output:   OUT_M1..OUT_M4 = motors on pins 2..5 (ESC protocol esc_proto)
//                         OUT_S1..OUT_S4 = servos on pins 6..9 (servo PWM, centre/travel/direction per servo as parameters)
//     Signs (vehicle frame, for a tailsitter = hover attitude):
//         Roll  +  : right side should go down  -> outputs that cause this get +
//         Pitch +  : front side should go down
//         Yaw   +  : counter-clockwise rotation (from above)
//     Motors:   output = throttle * T + roll * R + pitch * P + yaw * Y  (T usually 1.0)
//                         If 100 % is exceeded, all motors are lowered together, never below mot_idle.
//     Servos:   deflection = roll * R + pitch * P + yaw * Y + throttle * T  (-1..+1 = -travel..+travel)
//                         Servos follow the controller as soon as armed (also at zero throttle, for bench checks).
//     R, P, Y are the PID outputs (typically -0.4..+0.4). Yaw is additionally multiplied by mot_yawsign.
//     Outputs not listed in the table: motors zero throttle, servos centred.
//     Rule of thumb for weights: motors 1.0 per axis; servos 1.0..3.0 (corresponds to bi_elvgain for the bicopter).

enum { OUT_M1 = 1, OUT_M2, OUT_M3, OUT_M4, OUT_S1, OUT_S2, OUT_S3, OUT_S4, OUT_M5 };   // OUT_M5 since v0.37 (pin 23)
const int NMOT = 5;                       // motor outputs M1..M5 (M5 only with the quad plane tables)
// No function definitions here: the Arduino IDE inserts its prototypes before the first function, and that must
// come after the structs (Port, Param, TrEvent). motorIndex() is in section 9 next to mixAdd().

// ---- 0: Quad X (Betaflight spin directions) ----
static const MixRow MIX_QUADX[] = {
  { OUT_M1, 1.0f,  1.0f, -1.0f,  1.0f, "Motor front left - CW" },
  { OUT_M2, 1.0f, -1.0f, -1.0f, -1.0f, "Motor front right - CCW" },
  { OUT_M3, 1.0f,  1.0f,  1.0f, -1.0f, "Motor rear left - CCW" },
  { OUT_M4, 1.0f, -1.0f,  1.0f,  1.0f, "Motor rear right - CW" },
};

// ---- 1: Bicopter tailsitter, hover (servo weights are multiplied by bi_elvgain) ----
static const MixRow MIX_BICOPTER[] = {
  { OUT_M1, 1.0f,  1.0f,  0.0f,  0.0f, "Motor left wing" },
  { OUT_M2, 1.0f, -1.0f,  0.0f,  0.0f, "Motor right wing (counter-rotating)" },
  { OUT_S1, 0.0f,  0.0f,  1.0f,  1.0f, "Elevon left" },
  { OUT_S2, 0.0f,  0.0f,  1.0f, -1.0f, "Elevon right" },
};

// ---- 2: CUSTOM - edit freely here, then recompile ----
// Template: Quad X (so it flies like layout 0 until you change the table).
static const MixRow MIX_CUSTOM[] = {
  { OUT_M1, 1.0f,  1.0f, -1.0f,  1.0f, "Motor front left - CW" },
  { OUT_M2, 1.0f, -1.0f, -1.0f, -1.0f, "Motor front right - CCW" },
  { OUT_M3, 1.0f,  1.0f,  1.0f, -1.0f, "Motor rear left - CCW" },
  { OUT_M4, 1.0f, -1.0f,  1.0f,  1.0f, "Motor rear right - CW" },
};
// Example Quad X with 4 flaps in the prop wash that help with yaw:
//     ... four motor rows as above ...
//     { OUT_S1, 0.0f, 0.0f, 0.0f,  1.5f, "Flap front left" },
//     { OUT_S2, 0.0f, 0.0f, 0.0f, -1.5f, "Flap front right" }, etc.

// ---- 3: tricopter, rear motor tilts (yaw via the tilt servo S3; S1/S2 stay free for elevons) ----
// Front arms at +-60 deg, rear arm straight back (weights as Betaflight TRI). Front motors counter-rotating; the
// remaining torque is trimmed by the tilt servo (I term). Servo centre (sv3_center) = rear motor vertical.
static const MixRow MIX_TRI1[] = {
  { OUT_M1, 1.0f,  1.0f, -0.667f, 0.0f, "Motor front left" },
  { OUT_M2, 1.0f, -1.0f, -0.667f, 0.0f, "Motor front right (counter-rotating to M1)" },
  { OUT_M3, 1.0f,  0.0f,  1.333f, 0.0f, "Motor rear" },
  { OUT_S3, 0.0f,  0.0f,  0.0f,   1.0f, "Tilt servo rear motor (yaw)" },
};
// ---- 4: tricopter, both front motors tilt (yaw: tilted in opposite directions), rear motor fixed ----
// Tilt servos S3 (left) and S4 (right), S1/S2 stay free for elevons. Servo positive = motor tilts forward.
// Nose left: right motor forward, left motor back. Servo centres (sv3/sv4_center) = front motors vertical,
// +100 % (sv3/sv4_throw) = motors horizontal: as VTOL with tilting_motors = 1 they tilt over with the fader.
static const MixRow MIX_TRI2[] = {
  { OUT_M1, 1.0f,  1.0f, -0.667f, 0.0f, "Motor front left (tilting)" },
  { OUT_M2, 1.0f, -1.0f, -0.667f, 0.0f, "Motor front right (tilting, counter-rotating to M1)" },
  { OUT_M3, 1.0f,  0.0f,  1.333f, 0.0f, "Motor rear" },
  { OUT_S3, 0.0f,  0.0f,  0.0f,  -1.0f, "Tilt servo motor front left (yaw)" },
  { OUT_S4, 0.0f,  0.0f,  0.0f,   1.0f, "Tilt servo motor front right (yaw)" },
};

#define MIX_ENTRY(n, t, bi, tilt) { n, t, (uint8_t)(sizeof(t) / sizeof(t[0])), bi, tilt }
static const MixerDef MIXERS[] = {
  MIX_ENTRY("Quad X",              MIX_QUADX,    false, 0x00),
  MIX_ENTRY("Bicopter-Tailsitter", MIX_BICOPTER, true,  0x00),
  MIX_ENTRY("Custom",   MIX_CUSTOM,   false, 0x00),
  MIX_ENTRY("Tricopter (rear motor tilting)",    MIX_TRI1, false, 0x00),   // since v0.33, rear tilt = yaw only
  MIX_ENTRY("Tricopter (front motors tilting)", MIX_TRI2, false, 0x0C),   // since v0.33, S3/S4 tilt in the transition
};
const int MIXER_COUNT = sizeof(MIXERS) / sizeof(MIXERS[0]);

// =====================================================================
// 1c. FORWARD FLIGHT MIXER DEFINITIONS (VTOL, parameter fw_frame_type)
// =====================================================================
// Same row format as section 1b, but the axes are those of the AIRPLANE (forward flight attitude):
//     Roll  +  : right wing down (rotation about the flight direction)
//     Pitch +  : nose down
//     Yaw   +  : nose to the left
// The airplane frame is the vehicle frame (hover) pitched forward by transition_angle.
// During the transition the outputs are blended: (1 - trPos) * hover table + trPos * forward flight table.
// Motors that are only in one of the tables fade in/out and stop when their share is zero.
// tiltMask: servos that tilt motors (bit 0 = S1 ... bit 3 = S4), only used with tilting_motors = 1:
//     they move from 0 % (centre = motor vertical, hover) to +100 % (= svN_throw, horizontal) with trPos; the hover
//     table may add its own deflection (tricopter yaw) on top. Tilt masks of the hover layout and of the forward
//     flight table are combined.

// ---- 0: flying wing (also the bicopter tailsitter in forward flight): elevons S1/S2, motors M1/M2 ----
// Motor yaw (thrust difference) is limited by fw_yaw_mot (0 = no yaw in forward flight, like a pure flying wing).
// With transition_angle = 90 this is exactly the hover table of the bicopter, expressed in airplane axes:
// thrust difference = airplane yaw, elevons opposite = airplane roll, elevons together = pitch.
static const MixRow FW_FLYINGWING[] = {
  { OUT_M1, 1.0f,  0.0f,  0.0f, -1.0f, "Motor left (yaw by differential thrust)" },
  { OUT_M2, 1.0f,  0.0f,  0.0f,  1.0f, "Motor right (yaw by differential thrust)" },
  { OUT_S1, 0.0f,  1.0f,  1.0f,  0.0f, "Elevon left" },
  { OUT_S2, 0.0f, -1.0f,  1.0f,  0.0f, "Elevon right" },
};
// ---- 1: tandem wing / canard (e.g. like Skyfly Axe): main wing with ailerons, canard with elevator ----
// Four motors at the wing tips, fixed at 45 deg up/forward (same order as Quad X: M1 front left, M2 front right,
// M3 rear left, M4 rear right). In forward flight they give thrust and, with fw_yaw_mot > 0, yaw by thrust
// difference left/right (nose left = more thrust on the right). In hover (vehicle pitched up by transition_angle = 45) they work as Quad X (frame_type = 0).
// Servo positive = trailing edge down. Canard in front of the centre of gravity: nose down = canard trailing edge up.
// If the canard has only one servo, use S3 and leave S4 free.
static const MixRow FW_TANDEM[] = {
  { OUT_M1, 1.0f,  0.0f,  0.0f, -1.0f, "Motor front left (thrust + yaw)" },
  { OUT_M2, 1.0f,  0.0f,  0.0f,  1.0f, "Motor front right (thrust + yaw)" },
  { OUT_M3, 1.0f,  0.0f,  0.0f, -1.0f, "Motor rear left (thrust + yaw)" },
  { OUT_M4, 1.0f,  0.0f,  0.0f,  1.0f, "Motor rear right (thrust + yaw)" },
  { OUT_S1, 0.0f,  1.0f,  0.0f,  0.0f, "Aileron left (main wing)" },
  { OUT_S2, 0.0f, -1.0f,  0.0f,  0.0f, "Aileron right (main wing)" },
  { OUT_S3, 0.0f,  0.0f, -1.0f,  0.0f, "Elevator canard left" },
  { OUT_S4, 0.0f,  0.0f, -1.0f,  0.0f, "Elevator canard right" },
};
// ---- 2: airplane: one motor, ailerons, elevator, rudder ----
// Servo positive = trailing edge down (rudder: trailing edge left). Directions per servo with svN_rev,
// per axis with fw_rev_*. As VTOL only where the motor assignment fits (M1 is also a hover motor in Quad X).
static const MixRow FW_PLANE[] = {
  { OUT_M1, 1.0f,  0.0f,  0.0f,  0.0f, "Motor (thrust)" },
  { OUT_S1, 0.0f,  1.0f,  0.0f,  0.0f, "Aileron left" },
  { OUT_S2, 0.0f, -1.0f,  0.0f,  0.0f, "Aileron right" },
  { OUT_S3, 0.0f,  0.0f,  1.0f,  0.0f, "Elevator" },
  { OUT_S4, 0.0f,  0.0f,  0.0f,  1.0f, "Rudder" },
};
// ---- 3: airplane with V-tail: one motor, ailerons, two ruddervators ----
// Pitch (nose down): both trailing edges down. Yaw (nose left): left surface trailing edge down, right one up
// (both trailing edges move to the left).
static const MixRow FW_VTAIL[] = {
  { OUT_M1, 1.0f,  0.0f,  0.0f,  0.0f, "Motor (thrust)" },
  { OUT_S1, 0.0f,  1.0f,  0.0f,  0.0f, "Aileron left" },
  { OUT_S2, 0.0f, -1.0f,  0.0f,  0.0f, "Aileron right" },
  { OUT_S3, 0.0f,  0.0f,  1.0f,  1.0f, "V-tail left" },
  { OUT_S4, 0.0f,  0.0f,  1.0f, -1.0f, "V-tail right" },
};
// ---- 4: quad plane (airplane + Quad X for hover): forward motor M5 on pin 23, two ailerons, elevator, rudder ----
// Hover: frame_type 0 (Quad X) on M1..M4, transition_angle 0 (the fuselage stays level), tilting_motors 0.
// Forward flight: M1..M4 stop (not in this table), M5 gives thrust. Servo signs as FW_PLANE.
static const MixRow FW_QPLANE[] = {
  { OUT_M5, 1.0f,  0.0f,  0.0f,  0.0f, "Motor M5 (thrust)" },
  { OUT_S1, 0.0f,  1.0f,  0.0f,  0.0f, "Aileron left" },
  { OUT_S2, 0.0f, -1.0f,  0.0f,  0.0f, "Aileron right" },
  { OUT_S3, 0.0f,  0.0f,  1.0f,  0.0f, "Elevator" },
  { OUT_S4, 0.0f,  0.0f,  0.0f,  1.0f, "Rudder" },
};
// ---- 5: quad plane with V-tail: as 4, S3/S4 ruddervators (mixing as FW_VTAIL) ----
static const MixRow FW_QPLANE_VTAIL[] = {
  { OUT_M5, 1.0f,  0.0f,  0.0f,  0.0f, "Motor M5 (thrust)" },
  { OUT_S1, 0.0f,  1.0f,  0.0f,  0.0f, "Aileron left" },
  { OUT_S2, 0.0f, -1.0f,  0.0f,  0.0f, "Aileron right" },
  { OUT_S3, 0.0f,  0.0f,  1.0f,  1.0f, "V-tail left" },
  { OUT_S4, 0.0f,  0.0f,  1.0f, -1.0f, "V-tail right" },
};
// Tricopter tilt rotor VTOL: frame_type 4 (tilt servos S3/S4, tiltMask in MIXERS) + fw_frame_type 0 (Nurfluegler,
// elevons S1/S2, motors M1/M2) + tilting_motors 1 + transition_angle 0. M3 at the rear stops in forward flight.

#define FW_ENTRY(n, t, bi, tilt) { n, t, (uint8_t)(sizeof(t) / sizeof(t[0])), bi, tilt }
static const FwMixerDef FW_MIXERS[] = {
  FW_ENTRY("Flying wing", FW_FLYINGWING, true, 0x00),
  FW_ENTRY("Tandem/canard ailerons and elevator", FW_TANDEM, false, 0x00),
  FW_ENTRY("Airplane", FW_PLANE, false, 0x00),
  FW_ENTRY("Airplane V-tail", FW_VTAIL, false, 0x00),
  FW_ENTRY("Airplane (quad VTOL)", FW_QPLANE, false, 0x00),                 // since v0.37
  FW_ENTRY("Airplane V-tail (quad VTOL)", FW_QPLANE_VTAIL, false, 0x00),    // since v0.37
};
const int FW_MIXER_COUNT = sizeof(FW_MIXERS) / sizeof(FW_MIXERS[0]);

#if WOVFC_TEENSY
#define SBUS_SERIAL Serial5            // RX5 = pin 21 (from receiver TX), TX5 = pin 20 (to receiver RX, telemetry)
#else
#define SBUS_SERIAL Serial1            // UART1: RX = GPIO5 (from receiver TX), TX = GPIO6 (to receiver RX, telemetry)
#endif
const bool SBUS_INVERTED = true;       // ELRS SBUS is normally inverted; if there is no signal, try false

// ---- ESC protocol ---------------------------------------------------------
// Selected via the parameter esc_proto (see section 8, motorsInit):
//     0 = standard PWM:  400 Hz, pulses 1000..2000 us
//     1 = OneShot125:   2000 Hz, pulses  125..250  us
//     2 = DShot600:     digital, 600 kbit/s, software output on the same pins (M1..M4, M5)
//     3 = DShot300
float escFreqHz = 400.0f;
float escMinUs  = 1000.0f;
float escMaxUs  = 2000.0f;

// ---- Receiver ---------------------------------------------------------------
const int CH_ROLL = 0, CH_PITCH = 1, CH_THR = 2, CH_YAW = 3, CH_ARM = 4;   // mode switch: parameter mode_ch, read with rcModeUs
const uint16_t ARM_SWITCH_US    = 1700;    // arm switch counts as "on" above this value
const uint16_t THR_ARM_MAX_US   = 1100;    // throttle must be below this to arm
const float    THR_STICK_LOW_US = 1050.0f; // throttle stick low

// ---- Sensor and timing ------------------------------------------------------------
const uint32_t LOOP_HZ      = 1000;
const uint32_t I2C_CLOCK_HZ = 400000;   // MPU6050 specification: 400 kHz
const uint8_t  MPU_DLPF_CFG = 1;        // 1 = approx. 188 Hz hardware lowpass (sensor then samples at 1 kHz)

// =====================================================================
// 2. PARAMETERS (changeable via USB, can be stored in EEPROM)
//       Default values and limits are in the PARAMS table further down.
// =====================================================================

float Kp[3], Ki[3], Kd[3];                       // Rate PID: roll, pitch, yaw
float Kff[3];                                    // Feedforward: output per deg/s of setpoint rate
float logMode;                                   // flight log: 0 = off, 1 = while armed, 2 = always
float logRate;                                   // flight log: records per second
float angleP, angleMax, angleMaxRate;            // Angle mode (angleMaxRate = maxdeg_rp_angle)
float rateRP, rateYaw;                           // maximum rates (rateRP = maxdeg_rp_rate, rateYaw = maxdeg_yaw_rate)
float rcExpo, rcDeadband;
float svHz;                                      // servo frequency (Hz)
float svCenter[4], svThrow[4], svRev[4];         // servo: centre (us), travel at +-100 % (us), reverse
float wifiArmOff;                                // 1 = ESP32 WiFi off when armed, 0 = stays on (test only)
float trimRoll, trimPitch;                       // level trim (degrees), measured by level calibration
float imuPitch, imuRoll, imuYaw;                 // IMU mounting orientation
float fltGyro, fltAcc, fltDterm, mahonyKp;       // Filters
float limI, limOutRP, limOutYaw;                 // Controller limits
float motIdle, motYawSign;                       // Motors
float revRoll, revPitch, revYaw;                 // reverse channel (0 = normal, 1 = reversed)
float rxProto;                                   // receiver protocol: 0 = SBUS, 1 = CRSF
char  droneName[25] = "";                       // vehicle name (text, max. 12 characters = max. 24 bytes UTF-8)
float armMaxTilt;                                // arm only below this tilt
float escProto = 0.0f;                           // ESC protocol: 0 = PWM 400 Hz, 1 = OneShot125, 2 = DShot600, 3 = DShot300
float fltGyroType, fltGyro2, fltDtermType, fltDterm2, fltYaw;   // filter types (0 PT1, 1 PT2, 2 PT3, 3 biquad), additional lowpasses
float ntcG1Hz, ntcG1Cut, ntcG2Hz, ntcG2Cut, ntcDHz, ntcDCut;  // static notch filters (centre, lower cutoff frequency)
float dynCount, dynMin, dynMax, dynQ;                         // dynamic notch
float frameType;                                 // layout: index into MIXERS (0 Quad X, 1 bicopter, 2 custom, 3/4 tricopter)
float biElvGain;                                 // bicopter: gain controller -> elevon deflection
float vtolEn;                                    // forward flight (parameter fw_en, up to v0.32 vtol_en): 0 = off, 1 = on
float hoverEn;                                   // hover (multicopter part): 0 = off, 1 = on (since v0.33)
float transitionAngle;                           // pitch angle between hover and forward flight (deg)
float transitionTime;                            // time of one full transition (fader 0 -> 1) in seconds
float fwFrameType;                               // forward flight mixer: index into FW_MIXERS
float tiltingMotors;                             // 0 = motors fixed, 1 = motors tilted by servos
float transitionCh;                              // receiver channel of the transition input (1-based)
float modeCh;                                    // receiver channel of the ANGLE/RATE switch (1-based, since v0.33)
float fwRateR, fwRateP, fwRateY;                 // RATE mode stick rates in forward flight, deg/s (since v0.35)
float trimHvRoll, trimHvPitch;                   // hover attitude trim in ANGLE mode, degrees (since v0.35)
float trimFwRoll, trimFwPitch;                   // forward flight output trim, % (since v0.35)
float langSel;                                   // language of configurator and flight report: 0 = de, 1 = en
float fwForceRate;                               // 1 = RATE mode in full forward flight regardless of the switch
float transitionMid;                             // transition position at stick/switch centre (1500 us)
float fwLimOut;                                  // output limit of the forward flight PIDs
float fwKp[3], fwKi[3], fwKd[3], fwKff[3];       // forward flight rate PID: airplane roll, pitch, yaw
float fwRev[3];                                  // reverse forward flight controller per axis (0/1)
float fwYawMot;                                  // forward flight: max. thrust difference per motor for yaw (0 = off)
float logReport;                                 // flight report (PDF on the SD card of the ESP32) at disarm: 0/1
float batDiv;                                    // battery voltage divider ratio (R1 + R2) / R2
float batCells;                                  // cells: 0 = automatic, 1..8
float batWarn;                                   // low voltage warning per cell (V), 0 = off
float curEn;                                     // since v0.43: analog current sensor on PIN_CURR: 0 = none, 1 = on
float curScale;                                  // current sensor sensitivity (mV per A)
float curOffset;                                 // current sensor output at 0 A (mV), "curcal" measures it
float batCapacity;                               // battery capacity (mAh), 0 = unknown (charge from the voltage)
float batWarnPct;                                // low battery warning at this remaining charge (%), 0 = off
float rxTelem;                                   // CRSF telemetry to the receiver on TX5 = pin 20: 0 = off, 1 = on
float airMode;                                   // Air Mode: 0 = off, 1 = on (control authority at zero throttle)
float gpsEn;                                     // GPS (Teensy: Serial3 pins 14/15, ESP32: UART2 GPIO3/4): 0 = off, 1 = on
float osdEn;                                    // FPV OSD, MSP DisplayPort (Teensy: Serial7, ESP32: drawn by ESP32 #2): 0 = off, 1 = on
float osdCh;                                     // OSD switch channel 6..16, 0 = none (low = OSD on, high = hidden)
float osdRes;                                    // OSD grid: 0 = HD 50 x 18, 1 = FHD 60 x 22 (smaller characters, v0.39)
// OSD elements (v0.39): one parameter osd_<name>_pos each. Value as integer:
//   0 = standard position (follows the grid), +2048 = own position: column in bits 0-5, row in bits 6-10,
//   +4096 = element hidden. Example: column 3, row 5, shown = 2048 + 3 + 5 * 64 = 2371.
enum { OE_SATS, OE_LATLON, OE_HDG, OE_TIME, OE_MW, OE_LQ, OE_VBAT, OE_CELL, OE_BATT, OE_SPEED, OE_ALT, OE_WARN, OE_ROLL, OE_PITCH, OE_MODE, OE_TRANS, OE_HOME, OE_AH, OE_CURR, OE_MAH, OE_COUNT };
float osdPos[OE_COUNT];
float osdFont;                                   // OSD font: 0 = Betaflight (FC answers "BTFL"), 1 = ArduPilot ("ARDU")
float osdAhMode;                                 // artificial horizon: 0 = always, 1 = hover only, 2 = forward flight only
float ledCount;                                  // LED strip (Teensy pin 16; not on the ESP32 board): number of LEDs, 0 = off
float ledBright;                                 // LED strip brightness in percent
float timeZone;                                  // time zone for the GPS time: standard offset to UTC in hours
float timeDst;                                   // daylight saving for the GPS time: 0 = none, 1 = EU rule

enum { HK_NONE = 0, HK_MOUNT = 1, HK_FILTER = 2, HK_RX = 4, HK_SERVO = 8, HK_MOTOR = 16, HK_FRAME = 32, HK_VTOL = 64, HK_OSD = 128 };

struct Param {
  const char* name;
  float* ptr;
  float def;
  float mn;
  float mx;
  uint8_t hook;
};

const Param PARAMS[] = {
  // IMPORTANT: only append new parameters at the END, otherwise stored EEPROM data no longer matches.
  // name           variable      default    min      max       hook
  {"rx_proto",      &rxProto,     1.0f,      0.0f,    1.0f,     HK_RX},     // default CRSF (since v0.33)
  {"roll_p",        &Kp[0],       0.0015f,   0.0f,    0.02f,    HK_NONE},
  {"roll_i",        &Ki[0],       0.0020f,   0.0f,    0.02f,    HK_NONE},
  {"roll_d",        &Kd[0],       0.00002f,  0.0f,    0.0005f,  HK_NONE},
  {"pitch_p",       &Kp[1],       0.0015f,   0.0f,    0.02f,    HK_NONE},
  {"pitch_i",       &Ki[1],       0.0020f,   0.0f,    0.02f,    HK_NONE},
  {"pitch_d",       &Kd[1],       0.00002f,  0.0f,    0.0005f,  HK_NONE},
  {"yaw_p",         &Kp[2],       0.0030f,   0.0f,    0.02f,    HK_NONE},
  {"yaw_i",         &Ki[2],       0.0005f,   0.0f,    0.02f,    HK_NONE},
  {"yaw_d",         &Kd[2],       0.0f,      0.0f,    0.0005f,  HK_NONE},
  {"angle_p",       &angleP,      5.0f,      0.0f,    15.0f,    HK_NONE},
  {"angle_max",     &angleMax,    35.0f,     5.0f,    60.0f,    HK_NONE},
  {"maxdeg_rp_angle", &angleMaxRate, 250.0f, 50.0f,   600.0f,   HK_NONE},   // until v0.33: angle_maxrate
  {"maxdeg_rp_rate",  &rateRP,      300.0f,  50.0f,   800.0f,   HK_NONE},   // until v0.33: rate_rp
  {"maxdeg_yaw_rate", &rateYaw,     200.0f,  50.0f,   600.0f,   HK_NONE},   // until v0.33: rate_yaw
  {"rc_expo",       &rcExpo,      0.30f,     0.0f,    1.0f,     HK_NONE},
  {"rc_deadband",   &rcDeadband,  0.02f,     0.0f,    0.10f,    HK_NONE},
  {"imu_pitch",     &imuPitch,    0.0f,      -180.0f, 180.0f,   HK_MOUNT},
  {"imu_roll",      &imuRoll,     0.0f,      -180.0f, 180.0f,   HK_MOUNT},
  {"imu_yaw",       &imuYaw,      0.0f,      -180.0f, 180.0f,   HK_MOUNT},
  {"flt_gyro",      &fltGyro,     150.0f,    20.0f,   400.0f,   HK_FILTER},
  {"flt_acc",       &fltAcc,      25.0f,     2.0f,    200.0f,   HK_FILTER},
  {"flt_dterm",     &fltDterm,    60.0f,     10.0f,   300.0f,   HK_FILTER},
  {"mahony_kp",     &mahonyKp,    0.5f,      0.0f,    5.0f,     HK_NONE},
  {"lim_i",         &limI,        0.15f,     0.0f,    0.5f,     HK_NONE},
  {"lim_out_rp",    &limOutRP,    0.40f,     0.05f,   0.6f,     HK_NONE},
  {"lim_out_yaw",   &limOutYaw,   0.25f,     0.05f,   0.5f,     HK_NONE},
  {"mot_idle",      &motIdle,     0.05f,     0.0f,    0.2f,     HK_NONE},
  {"mot_yawsign",   &motYawSign,  1.0f,      -1.0f,   1.0f,     HK_NONE},
  {"rev_roll",      &revRoll,     0.0f,      0.0f,    1.0f,     HK_NONE},
  {"rev_pitch",     &revPitch,    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"rev_yaw",       &revYaw,      0.0f,      0.0f,    1.0f,     HK_NONE},
  {"arm_maxtilt",   &armMaxTilt,  25.0f,     5.0f,    90.0f,    HK_NONE},
  {"trim_roll",     &trimRoll,    0.0f,      -30.0f,  30.0f,    HK_MOUNT},
  {"trim_pitch",    &trimPitch,   0.0f,      -30.0f,  30.0f,    HK_MOUNT},
  {"wifi_armoff",   &wifiArmOff,  1.0f,      0.0f,    1.0f,     HK_NONE},
  {"sv_hz",         &svHz,        50.0f,     40.0f,   400.0f,   HK_SERVO},
  {"sv1_center",    &svCenter[0], 1500.0f,   1000.0f, 2000.0f,  HK_NONE},
  {"sv1_throw",     &svThrow[0],  500.0f,    0.0f,    800.0f,   HK_NONE},
  {"sv1_rev",       &svRev[0],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"sv2_center",    &svCenter[1], 1500.0f,   1000.0f, 2000.0f,  HK_NONE},
  {"sv2_throw",     &svThrow[1],  500.0f,    0.0f,    800.0f,   HK_NONE},
  {"sv2_rev",       &svRev[1],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"sv3_center",    &svCenter[2], 1500.0f,   1000.0f, 2000.0f,  HK_NONE},
  {"sv3_throw",     &svThrow[2],  500.0f,    0.0f,    800.0f,   HK_NONE},
  {"sv3_rev",       &svRev[2],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"sv4_center",    &svCenter[3], 1500.0f,   1000.0f, 2000.0f,  HK_NONE},
  {"sv4_throw",     &svThrow[3],  500.0f,    0.0f,    800.0f,   HK_NONE},
  {"sv4_rev",       &svRev[3],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"esc_proto",     &escProto,    1.0f,      0.0f,    3.0f,     HK_MOTOR},   // 3 = DShot300; default OneShot125 (v0.33)
  {"flt_gyro_type", &fltGyroType, 0.0f,      0.0f,    3.0f,     HK_FILTER},
  {"flt_gyro2",     &fltGyro2,    0.0f,      0.0f,    450.0f,   HK_FILTER},
  {"flt_dterm_type",&fltDtermType,0.0f,      0.0f,    3.0f,     HK_FILTER},
  {"flt_dterm2",    &fltDterm2,   0.0f,      0.0f,    300.0f,   HK_FILTER},
  {"flt_yaw",       &fltYaw,      0.0f,      0.0f,    300.0f,   HK_FILTER},
  {"ntc_g1hz",      &ntcG1Hz,     0.0f,      0.0f,    450.0f,   HK_FILTER},
  {"ntc_g1cut",     &ntcG1Cut,    0.0f,      0.0f,    440.0f,   HK_FILTER},
  {"ntc_g2hz",      &ntcG2Hz,     0.0f,      0.0f,    450.0f,   HK_FILTER},
  {"ntc_g2cut",     &ntcG2Cut,    0.0f,      0.0f,    440.0f,   HK_FILTER},
  {"ntc_dhz",       &ntcDHz,      0.0f,      0.0f,    450.0f,   HK_FILTER},
  {"ntc_dcut",      &ntcDCut,     0.0f,      0.0f,    440.0f,   HK_FILTER},
  {"dyn_count",     &dynCount,    0.0f,      0.0f,    3.0f,     HK_FILTER},
  {"dyn_min",       &dynMin,      90.0f,     50.0f,   300.0f,   HK_FILTER},
  {"dyn_max",       &dynMax,      400.0f,    100.0f,  450.0f,   HK_FILTER},
  {"dyn_q",         &dynQ,        3.5f,      1.0f,    10.0f,    HK_FILTER},
  {"frame_type",    &frameType,   0.0f,      0.0f,    (float)(MIXER_COUNT - 1), HK_FRAME},
  {"bi_elvgain",    &biElvGain,   2.0f,      0.1f,    5.0f,     HK_NONE},
  {"roll_ff",       &Kff[0],      0.0f,      0.0f,    0.005f,   HK_NONE},
  {"pitch_ff",      &Kff[1],      0.0f,      0.0f,    0.005f,   HK_NONE},
  {"yaw_ff",        &Kff[2],      0.0f,      0.0f,    0.005f,   HK_NONE},
  {"log_mode",      &logMode,     1.0f,      0.0f,    2.0f,     HK_NONE},   // default: log while armed (since v0.33)
  {"log_rate",      &logRate,     100.0f,    10.0f,   200.0f,   HK_NONE},
  {"fw_en",         &vtolEn,      1.0f,      0.0f,    1.0f,     HK_VTOL},   // up to v0.32 "vtol_en"
  {"transition_angle", &transitionAngle, 90.0f, 0.0f, 90.0f,    HK_VTOL},
  {"transition_time", &transitionTime, 3.0f,  0.5f,    10.0f,    HK_NONE},
  {"fw_frame_type", &fwFrameType, 2.0f,      0.0f,    (float)(FW_MIXER_COUNT - 1), HK_VTOL},
  {"tilting_motors",&tiltingMotors, 0.0f,    0.0f,    1.0f,     HK_VTOL},
  {"transition_ch", &transitionCh, 7.0f,     6.0f,    16.0f,    HK_NONE},
  {"transition_mid",&transitionMid, 0.5f,    0.0f,    1.0f,     HK_NONE},
  {"fw_lim_out",    &fwLimOut,    0.5f,      0.05f,   1.0f,     HK_NONE},     // v0.22: slot of fw_gain
  {"fw_roll_p",     &fwKp[0],     0.0010f,   0.0f,    0.02f,    HK_NONE},
  {"fw_roll_i",     &fwKi[0],     0.0010f,   0.0f,    0.02f,    HK_NONE},
  {"fw_roll_d",     &fwKd[0],     0.0f,      0.0f,    0.0005f,  HK_NONE},
  {"fw_roll_ff",    &fwKff[0],    0.0020f,   0.0f,    0.005f,   HK_NONE},
  {"fw_pitch_p",    &fwKp[1],     0.0010f,   0.0f,    0.02f,    HK_NONE},
  {"fw_pitch_i",    &fwKi[1],     0.0010f,   0.0f,    0.02f,    HK_NONE},
  {"fw_pitch_d",    &fwKd[1],     0.0f,      0.0f,    0.0005f,  HK_NONE},
  {"fw_pitch_ff",   &fwKff[1],    0.0020f,   0.0f,    0.005f,   HK_NONE},
  {"fw_yaw_p",      &fwKp[2],     0.0015f,   0.0f,    0.02f,    HK_NONE},
  {"fw_yaw_i",      &fwKi[2],     0.0005f,   0.0f,    0.02f,    HK_NONE},
  {"fw_yaw_d",      &fwKd[2],     0.0f,      0.0f,    0.0005f,  HK_NONE},
  {"fw_yaw_ff",     &fwKff[2],    0.0f,      0.0f,    0.005f,   HK_NONE},
  {"fw_rev_roll",   &fwRev[0],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"fw_rev_pitch",  &fwRev[1],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"fw_rev_yaw",    &fwRev[2],    0.0f,      0.0f,    1.0f,     HK_NONE},
  {"fw_yaw_mot",    &fwYawMot,    0.0f,      0.0f,    0.5f,     HK_NONE},
  {"log_report",    &logReport,   1.0f,      0.0f,    1.0f,     HK_NONE},
  {"bat_div",       &batDiv,      11.0f,     1.0f,    40.0f,    HK_NONE},
  {"bat_cells",     &batCells,    0.0f,      0.0f,    8.0f,     HK_NONE},
  {"bat_warn",      &batWarn,     3.5f,      0.0f,    4.2f,     HK_NONE},
  {"rx_telem",      &rxTelem,     1.0f,      0.0f,    1.0f,     HK_RX},
  {"air_mode",      &airMode,     1.0f,      0.0f,    1.0f,     HK_NONE},
  {"gps_en",        &gpsEn,       0.0f,      0.0f,    1.0f,     HK_NONE},
  {"time_zone",     &timeZone,    1.0f,    -12.0f,   14.0f,     HK_NONE},
  {"time_dst",      &timeDst,     1.0f,      0.0f,    1.0f,     HK_NONE},
  {"led_count",     &ledCount,    0.0f,      0.0f,   16.0f,     HK_NONE},   // since v0.33
  {"led_bright",    &ledBright,   40.0f,     5.0f,  100.0f,     HK_NONE},
  {"hover_en",      &hoverEn,     0.0f,      0.0f,    1.0f,     HK_VTOL},   // since v0.33 (fw_en only = airplane)
  {"mode_ch",       &modeCh,      6.0f,      6.0f,   16.0f,     HK_NONE},   // since v0.33: ANGLE/RATE switch channel
  {"fw_maxdeg_roll_rate",  &fwRateR,    250.0f,  30.0f, 800.0f, HK_NONE},   // since v0.35
  {"fw_maxdeg_pitch_rate", &fwRateP,    150.0f,  30.0f, 800.0f, HK_NONE},
  {"fw_maxdeg_yaw_rate",   &fwRateY,    200.0f,  30.0f, 600.0f, HK_NONE},
  {"trim_hv_roll",   &trimHvRoll,  0.0f,     -15.0f,  15.0f,    HK_NONE},
  {"trim_hv_pitch",  &trimHvPitch, 0.0f,     -15.0f,  15.0f,    HK_NONE},
  {"trim_fw_roll",   &trimFwRoll,  0.0f,     -30.0f,  30.0f,    HK_NONE},
  {"trim_fw_pitch",  &trimFwPitch, 0.0f,     -30.0f,  30.0f,    HK_NONE},
  {"fw_force_rate",  &fwForceRate, 0.0f,      0.0f,    1.0f,    HK_NONE},
  {"lang",           &langSel,     0.0f,      0.0f,    1.0f,    HK_NONE},   // since v0.36: 0 = German, 1 = English
  {"osd_en",         &osdEn,       0.0f,      0.0f,    1.0f,    HK_OSD},    // since v0.38: MSP DisplayPort (Teensy: Serial7, ESP32: ESP32 #2)
  {"osd_ch",         &osdCh,       8.0f,      0.0f,   16.0f,    HK_NONE},   // OSD on/off switch: 0 = none, 6..16
  {"osd_res",        &osdRes,      0.0f,      0.0f,    1.0f,    HK_OSD},    // OSD grid: 0 = 50 x 18, 1 = 60 x 22
  // OSD elements: position and on/off (see osdPos), set in the tab "OSD" of the configurator
  {"osd_sats_pos",    &osdPos[OE_SATS],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_latlon_pos",  &osdPos[OE_LATLON], 0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_hdg_pos",     &osdPos[OE_HDG],    0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_time_pos",    &osdPos[OE_TIME],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_mw_pos",      &osdPos[OE_MW],     0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_lq_pos",      &osdPos[OE_LQ],     0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_vbat_pos",    &osdPos[OE_VBAT],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_cell_pos",    &osdPos[OE_CELL],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_batt_pos",    &osdPos[OE_BATT],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_speed_pos",   &osdPos[OE_SPEED],  0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_alt_pos",     &osdPos[OE_ALT],    0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_warn_pos",    &osdPos[OE_WARN],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_roll_pos",    &osdPos[OE_ROLL],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_pitch_pos",   &osdPos[OE_PITCH],  0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_mode_pos",    &osdPos[OE_MODE],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_trans_pos",   &osdPos[OE_TRANS],  0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_home_pos",    &osdPos[OE_HOME],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_font",       &osdFont,     0.0f,      0.0f,    1.0f,    HK_OSD},    // since v0.39: 0 = Betaflight, 1 = ArduPilot font
  {"osd_ah_mode",    &osdAhMode,   0.0f,      0.0f,    2.0f,    HK_NONE},   // horizon: 0 = always, 1 = hover, 2 = forward
  {"osd_ah_pos",     &osdPos[OE_AH],     0.0f,      0.0f, 8191.0f,    HK_NONE},   // artificial horizon (centre mark)
  // since v0.43: current sensor and battery capacity (always append at the end: EEPROM block is positional)
  {"cur_en",         &curEn,       0.0f,      0.0f,    1.0f,    HK_NONE},
  {"cur_scale",      &curScale,   26.4f,      1.0f,  200.0f,    HK_NONE},   // mV/A (ACS72981-100U3: 26.4)
  {"cur_offset",     &curOffset, 330.0f,      0.0f, 3000.0f,    HK_NONE},   // mV at 0 A (ACS72981-100U3: 330)
  {"bat_capacity",   &batCapacity, 0.0f,      0.0f, 50000.0f,   HK_NONE},   // mAh, 0 = unknown
  {"bat_warn_pct",   &batWarnPct, 20.0f,      0.0f,   60.0f,    HK_NONE},   // %, 0 = off
  {"osd_curr_pos",   &osdPos[OE_CURR],   0.0f,      0.0f, 8191.0f,    HK_NONE},
  {"osd_mah_pos",    &osdPos[OE_MAH],    0.0f,      0.0f, 8191.0f,    HK_NONE},
};
const int PARAM_COUNT = sizeof(PARAMS) / sizeof(PARAMS[0]);

// =====================================================================
// 3. GLOBAL VARIABLES
// =====================================================================

const uint8_t MPU_ADDR   = 0x68;
const float   GYRO_LSB   = 32.8f;       // +-1000 deg/s
const float   ACC_LSB    = 4096.0f;     // +-8 g
const float   DEG2RAD    = 0.017453292f;
const float   RAD2DEG    = 57.29577951f;
const uint32_t LOOP_US   = 1000000UL / LOOP_HZ;

float mountBase[3][3];                  // mounting orientation without level trim
float mountR[3][3];                     // rotation sensor -> vehicle
float gyroOff[3] = {0, 0, 0};           // gyro offsets (sensor frame, deg/s)
float gF[3] = {0, 0, 0};                // filtered gyro (sensor frame)
float aF[3] = {0, 0, 1};                // filtered accelerometer (sensor frame)
float gyroB[3] = {0, 0, 0};             // gyro in vehicle frame (deg/s)
float accB[3]  = {0, 0, 1};             // acceleration in vehicle frame (g)
float aAcc = 0.1f;                       // accelerometer filter coefficient (gyro/D: see filter building blocks)

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;   // attitude quaternion (vehicle frame -> world)
float roll_deg = 0, pitch_deg = 0, yaw_deg = 0;   // attitude of the CONTROL frame (= vehicle frame while trAngle = 0)
float pitchBody = 0;                    // pitch of the vehicle frame itself (hover reference, for the log)

// VTOL transition (section 10)
bool  vtolOn  = false;                  // fw_en active (forward flight controller and mixer in use)
bool  planeMode = false;                // fw_en on and hover_en off: airplane only (fader fixed at forward flight)
float trCmd   = 0.0f;                   // transition input from the receiver, 0 = hover .. 1 = forward flight
float trPos   = 0.0f;                   // fader position (follows trCmd at limited speed)
float trAngle = 0.0f;                   // current tilt of the control frame = trPos * transition_angle (deg)
float trRate  = 0.0f;                   // speed of the tilt (deg/s), pitch feedforward

// ---- Types used in function parameters ----
// They must stand before the first function of the sketch: the Arduino IDE inserts its automatic function
// prototypes there (for example portWrite(Port&) or trDeviation(TrEvent&)).

// ---- Command ports: 0 = USB, 1 = bridge ESP32 (Teensy: Serial1, ESP32 #1: SPI link to ESP32 #2) ----
struct Port {
  Stream*  io;
  bool     nonblock;          // true: drop lines instead of waiting when the send buffer is full
  bool     stalled;           // USB: the host did not read for a while, drop lines until there is room again
  uint8_t  streamMode;        // 0 off, 1 configurator, 2 readable (separate per port)
  uint32_t lastStreamMs;
  char     buf[96];
  int      len;
  int16_t  specPending;       // >0: this many spectrum lines (+ terminator) still to be sent on this port
  int16_t  paramPending;      // >0: this many parameter lines (+ terminator) of "pdump" still to be sent on this port
  int16_t  mixPending;        // >0: this many lines of "mixinfo" (+ terminator) still to be sent on this port
};
Port ports[2];
Port* curPort = &ports[0];    // port of the command being processed (replies go there)

// Transition statistics (VTOL, section 10b)
const int TR_EVT_MAX = 16;                       // stored transitions (ring buffer, the newest are kept)
const int TR_PUMP_LINES = 1 + TR_EVT_MAX;        // FV line + one FVE line per stored transition
const int X_PUMP_LINES = 2 + 15 + 40;           // FX, FG, track lines (TRK_LINES), events (EV_MAX), since v0.33
struct TrEvent {
  float t0, dur;                                 // start (armed seconds), duration of the fader movement (s)
  float pos0, pos1;                              // fader at start / end (0..1)
  float ang0, ang1;                              // commanded tilt at start / end (deg)
  float bp0, bp1, bpS;                           // vehicle pitch at start, at fader end, after settling (deg)
  float devP, devR;                              // max |deviation| from the angle setpoint (deg), start until settled
  float thrMin, thrMax;                          // throttle during the fader movement (0..1)
  float settle;                                  // settling time (s); -1 open, -2 not within 5 s, -3 next transition
                                                 // started first, -4 rate mode (no angle setpoint), -5 disarmed
  uint8_t flags;                                 // bit 0: aborted by disarming during the fader movement
};
struct TrStats {
  uint32_t total;                                // committed transitions (also index into the ring buffer)
  uint32_t nFwd, nBack, nFwdFull, nBackFull, nPart, nAbort;
  float    durFwdSum, durBackSum;                // sums of the complete ones (for the average)
  float    tFw, tPart;                           // time in forward flight / partly tilted (armed, s)
  float    devPMax, devRMax, settleMax;
  TrEvent  ev[TR_EVT_MAX];
  // recording state
  bool     moving;
  int8_t   dir;
  float    prevPos, stopS;
  TrEvent  cur;                                  // movement being recorded (committed when >= 5 %)
  int      settleIdx;                            // ring index of the transition waiting for settling, -1 = none
  float    settleT, stillS;
};
TrStats tstat;

#if WOVFC_TEENSY
// GPS (section 11e, since v0.33): u-blox on Serial3 (RX3 = pin 15 <- GPS TX, TX3 = pin 14 -> GPS RX)
#define GPS_SERIAL Serial3
#else
// GPS (section 11e, since v0.33): u-blox on UART2 (RX = GPIO39 <- GPS TX, TX = GPIO40 -> GPS RX)
#define GPS_SERIAL Serial2
#endif
struct GpsState {
  uint8_t  mode;               // 0 = searching, 1 = configuring, 2 = NMEA, 3 = UBX
  uint8_t  fix;                // 0 = no data, 1 = no fix, 2 = 2D, 3 = 3D
  uint8_t  sats;
  int32_t  lat, lon;           // degrees * 1e7
  float    altM;               // height above sea level (m)
  float    spd, crs, velD;     // ground speed (m/s), course (deg), vertical speed down (m/s)
  float    hAcc;               // horizontal accuracy (m), 0 = unknown
  float    hdop;               // dilution of precision (UBX: position DOP, NMEA: HDOP), 0 = unknown
  uint32_t lastMs;             // last valid solution
  uint32_t baud;
  uint32_t solutions;          // counter of received solutions
};
GpsState gps = {};
bool     homeSet = false;
int32_t  homeLat = 0, homeLon = 0;
float    homeAlt = 0;
float    gpsDist = 0, gpsAltRel = 0;      // distance from home (m), height above home (m)
// flight path for the map sketch: points relative to the track origin (first home since the statistics reset)
const int TRK_MAX = 300;
int16_t  trkX[TRK_MAX], trkY[TRK_MAX];    // metres east / north of the origin
uint16_t trkN = 0;
uint32_t trkStepMs = 1000, trkLastMs = 0;
bool     trkOrigin = false;
int32_t  trkLat0 = 0, trkLon0 = 0;
const int TRK_PER_LINE = 20;
const int TRK_LINES = (TRK_MAX + TRK_PER_LINE - 1) / TRK_PER_LINE;

#if WOVFC_TEENSY
// FPV OSD on Serial7, MSP DisplayPort (since v0.38, section 12d)
#define OSD_SERIAL Serial7
const uint32_t OSD_BAUD = 115200;        // wtfos msp-osd, HDZero and Walksnail default
uint8_t  osdTxBuf[1024], osdRxBuf[128];
bool     osdOn = false;                  // port open (osd_en)
#else
// FPV OSD (since v0.38): drawn by ESP32 #2 since v0.40 (section 12d). The FC keeps the settings and the states.
bool     osdOn = false;                  // OSD switched on (osd_en)
#endif
uint8_t  osdCols = 50, osdRows = 18;     // grid HD 50 x 18, or FHD 60 x 22 with osd_res = 1 (set in osdBegin)
#if WOVFC_TEENSY
uint32_t osdReqCount = 0, osdLastReqMs = 0, osdReqRate = 0, osdRateBase = 0, osdRateMs = 0, osdFrames = 0;
uint32_t osdFrameMs = 0, osdOptMs = 0;
uint8_t  osdPState = 0, osdPSize = 0, osdPCmd = 0, osdPCrc = 0, osdPIdx = 0, osdPBuf[64];   // request parser
uint8_t  osdOut[1400];                   // one screen as MSP frames
uint8_t  osdScr[22][60];                 // screen being composed (characters of the font, ' ' = empty)
uint8_t  osdSent[22][60];                // screen as last sent to the video transmitter
bool     osdFull = true;                 // next frame: clear the screen and send everything (start, grid change)
uint8_t  osdRefRow = 0;                  // next row that is sent completely (3 per frame, repairs lost writes)
uint16_t osdOutN = 0;
uint8_t  osdStage = 0;                   // next part of the screen to build (0 = start a new one)
bool     osdReady = false;               // screen complete, waiting for room in the transmit buffer
float    osdHdgOff = 0.0f;               // heading = IMU heading + offset learned from the GPS course
bool     osdHdgOk = false;
float    osdPctHold = -1.0f;             // estimated battery charge while armed (only goes down)
#endif
bool     osdDemo = false;                 // demo mode: all elements with simulated values (command osddemo)
uint32_t osdStatsT0 = 0;                  // flight statistics on the OSD since (ms, 0 = off): 30 s after disarming
bool     osdStatsDemo = false;            // ... with simulated values (preview "osdstats" without a flight / in the demo)
uint32_t osdDemoT0 = 0;                   // start of the demo (ms)
#if WOVFC_TEENSY
// Simulated values of the demo (filled by osdDemoVals, section 12d). Declared here, before all functions: the
// Arduino IDE puts its generated function prototypes in front of the first function, and they need this type.
struct OsdDemoVals {
  int sats, lq, mw, cells, ft;
  int32_t lat, lon;
  float spd, alt, dist, brg, cell, vbat, tr, cur, mah;
  bool batLow;
};
#else

// ---------------------------------------------------------------------
// 3b. LINK TO ESP32 #2 (SPI, since v0.40): frame layout and data blocks
// ---------------------------------------------------------------------
// ESP32 #1 (this FC) is the SPI master, ESP32 #2 the slave (mode 0, 8 MHz, CS active low). One transaction =
// LINK_FRAME bytes in both directions at the same time. Little endian. KEEP IDENTICAL IN wovFC43_Bridge (SPI part).
//   byte 0      'W'
//   byte 1      'F' = frame from the FC (MOSI), 'E' = frame from ESP32 #2 (MISO)
//   byte 2      LINK_VER
//   byte 3      sequence number (counts up per frame of this direction)
//   byte 4..5   cfgLen   bytes of the text command link in this frame
//   byte 6..7   logLen   bytes of the flight log (MOSI only, 0 in MISO)
//   byte 8..9   telLen   size of the data block (MOSI: LinkTel, MISO: LinkEspStat), 0 = none in this frame
//   byte 10..11 cfgFree  free room of the sender for command link bytes (receive buffer)
//   byte 12..13 logFree  MISO: free room of ESP32 #2 for flight log bytes; MOSI: 0
//   byte 14     ackSeq   sequence number of the last good frame received from the other side
//   byte 15     flags    MOSI: bit 0 armed, bit 1 WiFi allowed (like the "W" line)
//   byte 16..   payload  cfg bytes, then log bytes, then the data block
//   last 2      CRC16-CCITT (poly 0x1021, start 0xFFFF) over bytes 0 .. 16 + cfgLen + logLen + telLen - 1
// Flow control: ESP32 #2 prepares exactly one transaction at a time; it fills cfgFree / logFree right before it
// queues the next transaction, after it has processed every frame received so far. The FC then never sends more
// than (free - bytes sent in the frame during which that value arrived). Frames with a wrong CRC are dropped
// (no repetition; the SPI lines are short).
// Handshake: ESP32 #2 raises RDY when its next transaction is queued and lowers it when the transaction is done.
// The FC starts a transaction only after a rising edge on RDY (or RDY high for more than 20 ms).
const int      LINK_FRAME      = 512;
const int      LINK_HDR        = 16;
const int      LINK_PAYLOAD    = LINK_FRAME - LINK_HDR - 2;    // 494 bytes
const uint32_t LINK_SPI_HZ     = 8000000;
const uint8_t  LINK_VER        = 1;
const uint32_t LINK_TEL_MS     = 50;                           // OSD data block: 20 Hz
const uint32_t LINK_TIMEOUT_MS = 500;                          // no good frame for this long = link down

// Data block FC -> ESP32 #2 (OSD and later more). Packed, little endian. KEEP IDENTICAL IN wovFC43_Bridge (SPI part).
const uint8_t LINK_TEL_VER = 2;                                // 2 since v0.43 (current sensor, 288 bytes)
enum { TF_ARMED = 1, TF_LINK = 2, TF_ANGLE = 4, TF_VTOL = 8, TF_PLANE = 16, TF_CALIB = 32, TF_IMUERR = 64,
       TF_ARMBLK = 128, TF_BATLOW = 256, TF_HOME = 512, TF_AIR = 1024, TF_GPSEN = 2048, TF_CRSF = 4096,
       TF_OSDDEMO = 8192, TF_OSDSTATS = 16384, TF_STATSDEMO = 32768 };
struct __attribute__((packed)) LinkTel {
  uint8_t  ver;                  // LINK_TEL_VER
  uint8_t  lang;                 // 0 = German, 1 = English (OSD texts are always English)
  uint16_t flags;                // TF_*
  uint32_t ms;                   // millis() of the FC
  float    roll, pitch, yaw;     // control frame in deg (pitch + = nose down, yaw + = counter-clockwise, as yaw_deg)
  float    pitchBody;            // pitch of the vehicle frame (hover reference), deg
  float    trPos, trAngle;       // transition fader 0..1, tilt in deg
  float    vbat;                 // battery voltage (0 = no battery)
  uint8_t  cells;                // cell count (0 = unknown)
  uint8_t  ledState;             // LED strip state code (section 12b)
  uint8_t  timeSrc;              // 0 unknown, 1 configurator, 2 GPS
  uint8_t  rsvd0;
  uint16_t rc[16];               // receiver channels in us
  uint8_t  gpsFix, gpsSats;      // fix 0..3
  uint16_t gpsAgeMs;             // since the last GPS solution, 65535 = none
  int32_t  lat, lon;             // deg * 1e7
  float    altM, spd, crs, velD, hdop;   // m above sea level, m/s, deg, m/s down, DOP
  int32_t  homeLat, homeLon;
  float    homeAlt, homeDist, homeAltRel;  // m
  uint8_t  lq, txPow;            // CRSF link statistics: LQ %, uplink power (CRSF enum)
  int16_t  rssi;                 // dBm
  uint16_t lsAgeMs;              // since the last link statistics, 65535 = none
  uint16_t rsvd1;
  float    flightS;              // armed time of the running flight (s)
  float    lastFlightS;          // armed time of the last flight (s)
  float    gSpdMax, gDistMax, gPath, gAltMax, vMin, cellMin, accMax;   // statistics since power-up
  uint8_t  lqMin, lsSeen, gSeen, rsvd2;
  int16_t  rssiMin;
  uint16_t linkLoss;
  uint32_t armCount;
  uint8_t  osdEn, osdCh, osdRes, osdFont, osdAhMode, rsvd3[3];          // OSD parameters
  uint16_t osdPos[18];           // osd_*_pos in the order OE_SATS .. OE_AH
  uint32_t epoch;                // local time (s since 1970), 0 = unknown
  int16_t  tzMin;                // offset of local time to UTC (min)
  char     name[26];             // vehicle name (UTF-8, zero terminated)
  // since LINK_TEL_VER 2 (v0.43): current sensor
  uint16_t osdPos2[2];           // osd_curr_pos, osd_mah_pos
  float    curA;                 // current (A), -1 = no current sensor
  float    mah;                  // used since plug-in (mAh)
  float    remPct;               // remaining charge (%), -1 = unknown (OSD: from the cell voltage)
  float    mahArm, curMax;       // statistics: used while armed (mAh), max. current (A)
  uint16_t capacity;             // bat_capacity (mAh)
  uint8_t  rsvd4[6];
};
// Data block ESP32 #2 -> FC (status). KEEP IDENTICAL IN wovFC43_Bridge (SPI part).
struct __attribute__((packed)) LinkEspStat {
  uint8_t  ver;                  // LINK_TEL_VER
  uint8_t  osdConn;              // video transmitter asks (MSP requests within the last 2 s)
  uint8_t  osdCols, osdRows;
  uint16_t osdReqRate;           // MSP requests per second
  uint8_t  sdOk, wifiOn;         // SD card ready, WiFi on
  uint32_t osdFrames;            // OSD screens sent
  uint32_t rsvd;
};
#endif
#if !WOVFC_TEENSY
static_assert(LINK_HDR + sizeof(LinkTel) + 64 <= LINK_FRAME - 2, "LinkTel too large for one frame");
LinkEspStat linkEsp = {};
uint32_t    linkLastOkMs = 0;            // last good frame from ESP32 #2 (0 = never)
uint32_t    linkFrames = 0, linkErrors = 0;   // good frames / frames with a wrong CRC or header from ESP32 #2
#endif
// Switch channels mode_ch, transition_ch, osd_ch (1-based) must differ. Returns the clash or nullptr.
static const char* chanClash() {
  int m = (int)(modeCh + 0.5f), t = (int)(transitionCh + 0.5f), o = (int)(osdCh + 0.5f);
  if (o >= 6 && o == m) return "osd_ch = mode_ch";
  if (o >= 6 && o == t) return "osd_ch = transition_ch";
  if (m == t) return "mode_ch = transition_ch";
  return nullptr;
}
#if WOVFC_TEENSY
static bool osdConnected() { return osdOn && osdReqCount > 0 && (uint32_t)(millis() - osdLastReqMs) < 2000; }
#else
static bool linkUp() { return linkLastOkMs != 0 && (uint32_t)(millis() - linkLastOkMs) < LINK_TIMEOUT_MS; }
static bool osdConnected() { return osdOn && linkUp() && linkEsp.osdConn; }
#endif

// CRSF link statistics from the receiver (frame 0x14, since v0.33)
uint8_t  crsfLq = 0;
int16_t  crsfRssi = 0;                    // dBm (negative)
int8_t   crsfSnr = 0;
uint8_t  crsfTxPow = 0;                  // uplink transmit power of the radio module (CRSF enum, since v0.38)
uint32_t crsfLsMs = 0;                    // 0 = never received

// Event list (since v0.33): arm/disarm, mode, Air Mode, transitions, link, battery, GPS, shocks
enum { EV_ARM = 1, EV_DISARM, EV_MODE, EV_AIR, EV_TRANS, EV_LINKLOST, EV_LINKBACK, EV_BATLOW, EV_GPSFIX, EV_GPSLOST,
       EV_HOME, EV_SHOCK, EV_LQLOW };
struct EvEntry { uint32_t ms, ep; uint8_t type; int16_t a, b; };
const int EV_MAX = 40;
EvEntry  evBuf[EV_MAX];
uint16_t evTotal = 0;
static void evAdd(uint8_t type, int16_t a, int16_t b);
static void gpsOnArm();
static void gpsStats(float dt);
static void gpsUpdate();
static void gpsPrint();
static void gpsTestStart();
static void gpsTestPump();
static void xPumpLine(Port& p, int i);

// Battery (section 11c)
float    vbat = 0.0f;                   // battery voltage (V), smoothed
int      batCellsAuto = 0;              // cells found automatically (0 = not yet)
bool     batLow = false;                // low voltage warning active (until disarm)
float    batLowTimer = 0.0f;            // time below bat_warn (s)
float    batPresentS = 0.0f;            // time with a battery present (for the automatic cell count)
uint32_t batLastMs = 0;
// Current sensor and consumption (since v0.43)
float    curA = 0.0f;                   // current (A), smoothed (0.2 s)
float    curPinMv = 0.0f;               // sensor output (mV), smoothed, for "curcal"
float    batMah = 0.0f;                 // used since the battery was plugged in (mAh)
float    batStartPct = 100.0f;          // charge at plug-in, estimated from the resting voltage (%)
bool     batCapLow = false;             // remaining charge below bat_warn_pct (until disarm / new battery)

#if !WOVFC_TEENSY
// ---- Byte streams of the SPI link (section 3b): behave like a serial port towards the rest of the code ----
// Only used from the control loop (core 1), so no locking is needed.
class LinkChan : public Stream {
 public:
  LinkChan(uint8_t* tb, int tn, uint8_t* rb, int rn) : tx(tb), txSize(tn), rx(rb), rxSize(rn) {}
  int available() override { return rxCount; }
  int read() override {
    if (rxCount == 0) return -1;
    uint8_t c = rx[rxTail];
    if (++rxTail == rxSize) rxTail = 0;
    rxCount--;
    return c;
  }
  int peek() override { return rxCount ? rx[rxTail] : -1; }
  void flush() override {}
  int availableForWrite() override { return txSize - txCount; }
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* b, size_t len) override {
    int n = (int)len;
    if (n > txSize - txCount) n = txSize - txCount;    // never blocks: the callers check the room first
    int head = txTail + txCount;
    if (head >= txSize) head -= txSize;
    int k = txSize - head;                              // up to the end of the ring, then from the start
    if (k > n) k = n;
    memcpy(tx + head, b, k);
    memcpy(tx, b + k, n - k);
    txCount += n;
    return (size_t)n;
  }
  // link side
  int  txPending() const { return txCount; }
  void txPeek(uint8_t* d, int n) const {             // copy the oldest n bytes (n <= txPending)
    int k = txSize - txTail;
    if (k > n) k = n;
    memcpy(d, tx + txTail, k);
    memcpy(d + k, tx, n - k);
  }
  void txDrop(int n) {
    if (n > txCount) n = txCount;
    txTail += n;
    if (txTail >= txSize) txTail -= txSize;
    txCount -= n;
  }
  void txClear() { txTail = 0; txCount = 0; }
  int  rxFree() const { return rxSize - rxCount; }
  void rxPut(const uint8_t* s, int n) {
    if (n > rxSize - rxCount) n = rxSize - rxCount;    // full: the rest is dropped (the sender respects cfgFree)
    for (int i = 0; i < n; i++) {
      int p = rxTail + rxCount;
      if (p >= rxSize) p -= rxSize;
      rx[p] = s[i];
      rxCount++;
    }
  }
 private:
  uint8_t* tx; int txSize; int txTail = 0, txCount = 0;
  uint8_t* rx; int rxSize; int rxTail = 0, rxCount = 0;
};
static uint8_t linkCfgTxBuf[8192], linkCfgRxBuf[1024];      // command link (on the Teensy: 4 KB + UART)
static uint8_t linkLogTxBuf[16384], linkLogRxBuf[16];       // flight log (on the Teensy: 8 KB + UART)
LinkChan linkCfg(linkCfgTxBuf, sizeof(linkCfgTxBuf), linkCfgRxBuf, sizeof(linkCfgRxBuf));
LinkChan linkLog(linkLogTxBuf, sizeof(linkLogTxBuf), linkLogRxBuf, sizeof(linkLogRxBuf));

#endif
// NOTE: the first function definition of the sketch must come after all struct definitions, because the
// Arduino IDE inserts its generated function prototypes right before it (otherwise: "'Port' was not declared").
// Tilt between hover and forward flight; an airplane has none (the IMU level is the airplane attitude)
static inline float IRAM_ATTR trAngleMax() { return planeMode ? 0.0f : transitionAngle; }
static bool batPresent() { return vbat > 2.0f; }

static int batCellCount() {
  int c = (int)(batCells + 0.5f);
  if (c > 0) return c;
  return batCellsAuto;
}

static float batCellV() {
  int c = batCellCount();
  return c > 0 ? vbat / c : 0.0f;
}

static bool curOn() { return curEn > 0.5f; }

// Charge of a LiPo cell from its voltage (%), rough table in 5 % steps (at rest; under load the voltage sags)
static float batPctFromCell(float cv) {
  static const float V[] = {3.27f, 3.61f, 3.69f, 3.71f, 3.73f, 3.75f, 3.77f, 3.79f, 3.80f, 3.82f, 3.84f,
                            3.85f, 3.87f, 3.91f, 3.95f, 3.98f, 4.02f, 4.08f, 4.11f, 4.15f, 4.20f};
  if (cv <= V[0]) return 0.0f;
  if (cv >= V[20]) return 100.0f;
  int i = 0;
  while (i < 19 && cv > V[i + 1]) i++;
  return 5.0f * ((float)i + (cv - V[i]) / (V[i + 1] - V[i]));
}

// Remaining charge (%) from the current sensor and bat_capacity: charge at plug-in minus the used mAh.
// -1 = not available (no current sensor or capacity unknown): then the charge comes from the cell voltage.
static float batRemPct() {
  if (!curOn() || batCapacity < 1.0f || !batPresent()) return -1.0f;
  float p = batStartPct - batMah / batCapacity * 100.0f;
  return p < 0.0f ? 0.0f : (p > 100.0f ? 100.0f : p);
}


bool calibOK = false;
bool imuError = false;
int  ledState = 0;                       // LED strip status code (section 12b), also sent in the TG line
int  imuFailCount = 0;

// Receiver
uint16_t rc[16] = {1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
// ANGLE/RATE switch: channel from mode_ch (6..16, 1-based). Low = ANGLE, high = RATE.
static inline uint16_t IRAM_ATTR rcModeUs() {
  int ch = (int)(modeCh + 0.5f) - 1;
  if (ch < 5 || ch > 15) ch = 5;
  return rc[ch];
}
uint8_t  sbusBuf[25];
uint8_t  sbusIdx = 0;
uint8_t  crsfBuf[64];
uint8_t  crsfIdx = 0;
uint8_t  crsfTxIdx = 0;                 // CRSF telemetry: next frame in the schedule
uint32_t crsfTxMs = 0;                  // CRSF telemetry: time of the last frame
uint32_t crsfTxSent = 0, crsfTxSkip = 0;  // CRSF telemetry: frames written to the UART / skipped (send buffer full)
uint32_t lastFrameMs = 0;
bool     sbusFailsafe = true;

// Flight state
bool armed = false;
bool armSwitchSeenLow = false;
bool armBlocked = false;                 // disarmed and arming not possible for a reason other than the radio link
float rateSp[3] = {0, 0, 0};
float integ[3]  = {0, 0, 0};
float dF[3]     = {0, 0, 0};
float dPrev[3]  = {0, 0, 0};
float pidOut[3] = {0, 0, 0};
float pidP[3] = {0, 0, 0}, pidD[3] = {0, 0, 0}, pidF[3] = {0, 0, 0};   // PID terms (for the flight log)
float motorCmd[5] = {0, 0, 0, 0, 0};            // M1..M4, M5 (quad plane forward motor, since v0.37)
bool  m5Used = false;                           // M5 in the active forward flight table and VTOL/airplane on
float thrNorm = 0;
// Air Mode: once the throttle has been above AIR_START_THR after arming (= airborne), the controller keeps full
// authority at zero throttle (flips, rolls, dives with throttle cut). Off again at disarm.
const float AIR_START_THR = 0.15f;
bool  airborne = false;                          // throttle was above AIR_START_THR since arming
bool  airActive = false;                         // Air Mode in effect (air_mode = 1 and airborne)
bool  lowThrottle = true;
bool  angleMode = true;
float angSp[2] = {0, 0};                // angle mode: roll/pitch setpoint of the control frame (deg), for statistics

// ESC throttle calibration (PWM / OneShot125, section 11f, since v0.33)
uint8_t  escCalState = 0;                // 0 off, 1 maximum throttle, 2 back at minimum (shown for a few seconds)
bool     escCalHigh = false;             // true while all motor outputs send the maximum pulse
static void escCalUpdate();
static void escCalCommand(const char* a1, const char* a2);

// Motor test (disarmed only)
int      mtestMotor = 0;
float    mtestLevel = 0;
uint32_t mtestUntil = 0;

// Servos: setpoints -1..+1 (for now 0 = centre; later set by the mixer) and servo test (disarmed only)
float    servoCmd[4] = {0, 0, 0, 0};
int      stestServo = 0;
float    stestLevel = 0;
uint32_t stestUntil = 0;


#if WOVFC_TEENSY
static uint8_t espTxBuf[4096];
static uint8_t espRxBuf[512];
static inline void linkService() {}            // Teensy: the bridge is on UARTs, nothing to service
static void statusLed(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }
#else
static void linkService();      // section 3b: one SPI frame to/from ESP32 #2 (non-blocking)
static void statusLed(bool on); // section 12: RGB LED of the ESP32-S3-Zero
#endif

// A line is always written whole or not at all. A line cut in the middle (USB driver timeout on the Teensy when the
// host does not read) arrives as garbage in the configurator and breaks the following line as well.
static void portWrite(Port& p, const char* s, int n) {
  if (n <= 0) return;
  if (p.io->availableForWrite() < n) {
    if (p.nonblock || armed || p.stalled) return;               // never block the flight loop
    uint32_t t0 = millis();                                     // disarmed: wait briefly for the host to read
    while (p.io->availableForWrite() < n) {
      if ((uint32_t)(millis() - t0) > 50) { p.stalled = true; return; }   // nobody reads: drop, do not wait again
      linkService();
      yield();
    }
  }
  p.stalled = false;
  p.io->write((const uint8_t*)s, (size_t)n);
}

static void portVprintf(Port& p, const char* fmt, va_list ap) {
  char b[256];
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  if (n < 0) return;
  if (n > (int)sizeof(b) - 1) n = (int)sizeof(b) - 1;
  portWrite(p, b, n);
}

static void portf(Port& p, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
static void portf(Port& p, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  portVprintf(p, fmt, ap);
  va_end(ap);
}

// Reply to the port the command came from
static void reply(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void reply(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  portVprintf(*curPort, fmt, ap);
  va_end(ap);
}

// Message to all ports (events like ARMED/DISARMED)
static void logAll(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void logAll(const char* fmt, ...) {
  for (int i = 0; i < 2; i++) {
    va_list ap;
    va_start(ap, fmt);
    portVprintf(ports[i], fmt, ap);
    va_end(ap);
  }
}

// Heartbeat to the ESP32: "W,1" = WiFi allowed, "W,0" = switch WiFi off.
// Immediately on change, otherwise every 250 ms. If the heartbeat stops, the ESP32 switches WiFi off by itself.
static void motorsKeepAlive();   // Section 8: keeps DShot ESCs alive during blocking calibrations
static void logDateMsg();        // Section 11b: date message in the flight log

#if WOVFC_TEENSY
// ---- Date and time (Teensy RTC) ----
// Declared here and not at the top of the file: the Arduino IDE inserts its automatic function prototypes before
// the first function declaration it finds, and those need the types (Port, ...) defined above.
extern "C" {                                     // Teensy core (rtc.c): real-time clock, seconds
  unsigned long rtc_get(void);
  void rtc_set(unsigned long t);
}
// Like the Teensy Loader, the RTC holds LOCAL time. The configurator sets it with "time <UTC> <offset>".
// Without a coin cell the RTC starts at power-up with the compile time of the firmware; such a time is not used.
#else
// ---- Date and time (software clock, since v0.40) ----
// The ESP32-S3 has no real-time clock with a coin cell. This clock runs from millis() and holds LOCAL time.
// It is set by the configurator ("time <UTC> <offset>") or once per power-up by the GPS; until then it is unknown.
static uint32_t rtcBase = 0, rtcBaseMs = 0;
static unsigned long rtc_get() { return rtcBase ? rtcBase + (uint32_t)(millis() - rtcBaseMs) / 1000UL : 0UL; }
static void rtc_set(unsigned long t) { rtcBase = (uint32_t)t; rtcBaseMs = millis(); }
#endif
int32_t  tzMin = 0;                  // offset of local time to UTC in minutes (as sent by the configurator)
bool     timeSynced = false;         // set by the configurator or the GPS since power-up
uint8_t  timeSrc = 0;                // where the time comes from: 0 unknown, 1 configurator, 2 GPS, 3 RTC (coin cell)
bool     rtcBootOk = false;          // RTC already running with a plausible time at power-up (Teensy coin cell; ESP32: never)
uint32_t armEpoch = 0;               // local time at arming (0 = unknown)
uint32_t disarmEpoch = 0;            // local time at the last disarm (0 = unknown)
float    lastFlightS = 0;            // armed time of the last flight (s)

static int32_t daysFromCivil(int y, int m, int d) {          // days since 1970-01-01 (proleptic Gregorian)
  y -= m <= 2;
  int32_t era = (y >= 0 ? y : y - 399) / 400;
  int32_t yoe = y - era * 400;
  int32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

static void civilFromDays(int32_t z, int& y, int& m, int& d) {
  z += 719468;
  int32_t era = (z >= 0 ? z : z - 146096) / 146097;
  int32_t doe = z - era * 146097;
  int32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int32_t mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp < 10 ? mp + 3 : mp - 9;
  y = yoe + era * 400 + (m <= 2);
}

// Compile time of this firmware (local time), from __DATE__ ("Nov 13 2026") and __TIME__ ("14:05:33")
static uint32_t buildEpoch() {
  static const char* MON = "JanFebMarAprMayJunJulAugSepOctNovDec";
  const char* ds = __DATE__;
  const char* ts = __TIME__;
  int m = 1;
  for (int i = 0; i < 12; i++) if (strncmp(ds, MON + 3 * i, 3) == 0) m = i + 1;
  int d = atoi(ds + 4), y = atoi(ds + 7);
  int hh = atoi(ts), mm = atoi(ts + 3), ss = atoi(ts + 6);
  return (uint32_t)daysFromCivil(y, m, d) * 86400UL + hh * 3600UL + mm * 60UL + ss;
}

// Current local time in seconds since 1970, 0 = unknown
static uint32_t timeNow() {
  if (!timeSynced && !rtcBootOk) return 0;
  return (uint32_t)rtc_get();
}

// "2026-11-13 14:05:33"
static void fmtTime(char* b, size_t n, uint32_t t) {
  int y, m, d;
  civilFromDays((int32_t)(t / 86400UL), y, m, d);
  uint32_t s = t % 86400UL;
  snprintf(b, n, "%04d-%02d-%02d %02d:%02d:%02d", y, m, d, (int)(s / 3600), (int)(s / 60 % 60), (int)(s % 60));
}

// Time to the ESP32 (sets its clock for the file times on the SD card): "TM,<local time>,<offset min>"
static void timeSendEsp() {
  uint32_t t = timeNow();
  if (t) portf(ports[1], "TM,%lu,%ld\n", (unsigned long)t, (long)tzMin);
}

static void espHeartbeat() {
  static uint32_t last = 0, lastTm = 0;
  static int lastAllowed = -1;
  uint32_t now = millis();
  int allowed = (armed && wifiArmOff > 0.5f) ? 0 : 1;
  if (allowed != lastAllowed || (uint32_t)(now - last) >= 250) {
    last = now;
    lastAllowed = allowed;
    portf(ports[1], "W,%d\n", allowed);
  }
  if ((uint32_t)(now - lastTm) >= 5000) {        // the ESP32 may have restarted: repeat the time now and then
    lastTm = now;
    timeSendEsp();
  }
}

// =====================================================================
// 4. MATH AND MOUNTING ROTATION
// =====================================================================

static float lpfAlpha(float fc) {
  float dt = 1.0f / (float)LOOP_HZ;
  float rcc = 1.0f / (2.0f * PI * fc);
  return dt / (rcc + dt);
}

// ---------------------------------------------------------------------
// FILTER BUILDING BLOCKS (sample rate = LOOP_HZ)
// ---------------------------------------------------------------------
const float FS = (float)LOOP_HZ;
const float F_LIMIT = 0.45f * (float)LOOP_HZ;        // keep filter frequencies below the Nyquist limit

// PT1: simple first-order lowpass (type Pt1 is defined at the top near the includes)
static inline float IRAM_ATTR pt1Apply(Pt1& f, float x) { f.s += f.k * (x - f.s); return f.s; }

static inline float IRAM_ATTR biquadApply(Biquad& f, float x) {
  float y = f.b0 * x + f.b1 * f.x1 + f.b2 * f.x2 - f.a1 * f.y1 - f.a2 * f.y2;
  f.x2 = f.x1; f.x1 = x;
  f.y2 = f.y1; f.y1 = y;
  return y;
}
static void biquadReset(Biquad& f) { f.x1 = f.x2 = f.y1 = f.y2 = 0; }

static void biquadSetLpf(Biquad& f, float fc) {           // Butterworth, Q = 0.707
  if (fc > F_LIMIT) fc = F_LIMIT;
  float w = 2.0f * PI * fc / FS;
  float sn = sinf(w), cs = cosf(w);
  float alpha = sn / (2.0f * 0.70710678f);
  float a0 = 1.0f + alpha;
  f.b0 = (1.0f - cs) * 0.5f / a0;
  f.b1 = (1.0f - cs) / a0;
  f.b2 = f.b0;
  f.a1 = -2.0f * cs / a0;
  f.a2 = (1.0f - alpha) / a0;
}

static void IRAM_ATTR biquadSetNotch(Biquad& f, float fc, float q) {
  if (fc > F_LIMIT) fc = F_LIMIT;
  if (q < 0.1f) q = 0.1f;
  float w = 2.0f * PI * fc / FS;
  float sn = sinf(w), cs = cosf(w);
  float alpha = sn / (2.0f * q);
  float a0 = 1.0f + alpha;
  f.b0 = 1.0f / a0;
  f.b1 = -2.0f * cs / a0;
  f.b2 = f.b0;
  f.a1 = f.b1;
  f.a2 = (1.0f - alpha) / a0;
}

// Lowpass with selectable type: 0 = PT1, 1 = PT2, 2 = PT3, 3 = biquad. fc = 0 -> off.
// PT2/PT3 are several PT1 in series; the cutoff is corrected so that -3 dB lies at fc.

static void lpfSetup(Lpf& f, float fc, int type) {
  if (type < 0) type = 0;
  if (type > 3) type = 3;
  bool wasOn = f.on;
  bool typeChanged = (f.type != (uint8_t)type);
  f.on = fc > 0.0f;
  f.type = (uint8_t)type;
  if (!f.on) return;
  if (fc > F_LIMIT) fc = F_LIMIT;
  float corr = 1.0f;
  if (type == 1) corr = 1.553774f;              // 1 / sqrt(2^(1/2) - 1)
  if (type == 2) corr = 1.961459f;              // 1 / sqrt(2^(1/3) - 1)
  float k = lpfAlpha(fc * corr);
  for (int i = 0; i < 3; i++) f.p[i].k = k;
  biquadSetLpf(f.bq, fc);
  if (!wasOn || typeChanged) {                  // clear state only when switching
    for (int i = 0; i < 3; i++) f.p[i].s = 0;
    biquadReset(f.bq);
  }
}

static inline float IRAM_ATTR lpfApply(Lpf& f, float x) {
  if (!f.on) return x;
  switch (f.type) {
    case 0:  return pt1Apply(f.p[0], x);
    case 1:  return pt1Apply(f.p[1], pt1Apply(f.p[0], x));
    case 2:  return pt1Apply(f.p[2], pt1Apply(f.p[1], pt1Apply(f.p[0], x)));
    default: return biquadApply(f.bq, x);
  }
}

static void lpfReset(Lpf& f) {
  for (int i = 0; i < 3; i++) f.p[i].s = 0;
  biquadReset(f.bq);
}

// Static notch: centre hz, lower cutoff cut (like Betaflight). Off if hz = 0 or cut >= hz.

static void notchSetup(Notch& n, float hz, float cut) {
  bool wasOn = n.on;
  n.on = (hz > 0.0f && cut > 0.0f && cut < hz && hz <= F_LIMIT);
  if (!n.on) return;
  float q = hz * cut / (hz * hz - cut * cut);
  biquadSetNotch(n.bq, hz, q);
  if (!wasOn) biquadReset(n.bq);
}

static inline float IRAM_ATTR notchApply(Notch& n, float x) { return n.on ? biquadApply(n.bq, x) : x; }

// ---------------------------------------------------------------------
// FILTER INSTANCES
// ---------------------------------------------------------------------
Lpf   gyroLpf1[3], gyroLpf2[3];
Notch gyroNotch1[3], gyroNotch2[3];
Lpf   dtermLpf1[3], dtermLpf2[3];
Notch dtermNotch[3];
Pt1   yawPLpf;
bool  yawPLpfOn = false;
Lpf   fwDtLpf1[3], fwDtLpf2[3];             // D term filters of the forward flight controller (same settings)
Notch fwDtNotch[3];
Pt1   fwYawPLpf;

// ---- Dynamic notch ----
#if WOVFC_TEENSY
// For each axis the last 128 gyro samples (before all filters) are collected. Every 10 control loops the spectrum
#else
// For each axis the last 128 gyro samples (before all filters) are collected. Every 10 ms the spectrum
#endif
// of one axis is computed in the range dyn_min..dyn_max (DFT with Hann window, resolution 7.8 Hz),
// the strongest peaks are found and the notch filters of that axis are moved there.
#if !WOVFC_TEENSY
// Since v0.40 the spectrum and the peak search run on core 0 (background task, section 4b); the control loop
// (core 1) only collects the samples, takes over the peaks and moves the filters.
#endif
const int DN_N   = 128;
const int DN_MAX = 3;
float dnBuf[3][DN_N];
volatile int  dnIdx = 0;
volatile bool dnFull = false;
float dnWin[DN_N];
float dnCos[DN_N], dnSin[DN_N];
#if WOVFC_TEENSY
float dnFreq[3][DN_MAX];                 // current centre frequency per notch (0 = not active yet)
#else
float dnFreq[3][DN_MAX];                 // current centre frequency per notch (0 = not active yet), core 1
#endif
Biquad dnFilt[3][DN_MAX];
#if WOVFC_TEENSY
int   dnAxis = 0;
#else
int   dnAxis = 0;                        // core 0: axis of the next analysis
#endif
uint32_t dnTick = 0;
bool  dnTablesOk = false;
#if !WOVFC_TEENSY
// Result of the peak search (core 0 -> core 1), protected by dnMux
struct DnResult { float f[DN_MAX]; uint8_t n; uint32_t seq, gen; };
DnResult dnRes[3];
uint32_t dnSeen[3] = {0, 0, 0};          // core 1: last result taken over
volatile uint32_t dnGen = 0;             // counts dynNotchReset(): results of an older generation are ignored
portMUX_TYPE dnMux = portMUX_INITIALIZER_UNLOCKED;
#endif

static void dynNotchTables() {
  for (int n = 0; n < DN_N; n++) {
    dnWin[n] = 0.5f - 0.5f * cosf(2.0f * PI * n / (DN_N - 1));
    dnCos[n] = cosf(2.0f * PI * n / DN_N);
    dnSin[n] = sinf(2.0f * PI * n / DN_N);
  }
  dnTablesOk = true;
}

static void dynNotchReset() {
#if !WOVFC_TEENSY
  dnGen = dnGen + 1;
#endif
  for (int a = 0; a < 3; a++) {
    for (int i = 0; i < DN_MAX; i++) {
      dnFreq[a][i] = 0.0f;
      biquadReset(dnFilt[a][i]);
    }
    for (int n = 0; n < DN_N; n++) dnBuf[a][n] = 0.0f;
  }
  dnIdx = 0;
  dnFull = false;
}

static inline void IRAM_ATTR dynNotchPush(const float g[3]) {
  if (dynCount < 0.5f) return;
  for (int a = 0; a < 3; a++) dnBuf[a][dnIdx] = g[a];
  dnIdx = (dnIdx + 1) & (DN_N - 1);
  if (dnIdx == 0) dnFull = true;
}

static inline float dynNotchApply(int axis, float x) {
  int cnt = (int)(dynCount + 0.5f);
  for (int i = 0; i < cnt; i++) {
    if (dnFreq[axis][i] > 0.0f) x = biquadApply(dnFilt[axis][i], x);
  }
  return x;
}

#if WOVFC_TEENSY
// Compute the spectrum of one axis and update the notch filters (approx. 20 us at 600 MHz)
#else
// Compute the spectrum of one axis and find the peaks. Runs on core 0 (background task); the result goes to
// dnRes, the control loop moves the filters (dynNotchUpdate).
#endif
static void dynNotchAnalyze(int axis) {
  int cnt = (int)(dynCount + 0.5f);
  if (cnt < 1 || !dnFull) return;
  if (cnt > DN_MAX) cnt = DN_MAX;
#if !WOVFC_TEENSY
  const uint32_t gen = dnGen;
#endif
  const float binHz = FS / DN_N;
  int kMin = (int)(dynMin / binHz);
  int kMax = (int)(dynMax / binHz + 0.999f);
  if (kMin < 2) kMin = 2;
  if (kMax > DN_N / 2 - 2) kMax = DN_N / 2 - 2;
  if (kMax <= kMin + 2) return;

  float x[DN_N];
#if !WOVFC_TEENSY
  const int i0 = dnIdx;                         // oldest sample (the loop keeps writing meanwhile: harmless)
  for (int n = 0; n < DN_N; n++) x[n] = dnBuf[axis][(i0 + n) & (DN_N - 1)];
#endif
  float mean = 0;
#if WOVFC_TEENSY
  for (int n = 0; n < DN_N; n++) mean += dnBuf[axis][(dnIdx + n) & (DN_N - 1)];
#else
  for (int n = 0; n < DN_N; n++) mean += x[n];
#endif
  mean /= DN_N;
#if WOVFC_TEENSY
  for (int n = 0; n < DN_N; n++) x[n] = (dnBuf[axis][(dnIdx + n) & (DN_N - 1)] - mean) * dnWin[n];
#else
  for (int n = 0; n < DN_N; n++) x[n] = (x[n] - mean) * dnWin[n];
#endif

  float mag[DN_N / 2];
  float sum = 0;
  for (int k = kMin - 1; k <= kMax + 1; k++) {
    float re = 0, im = 0;
    int idx = 0;
    for (int n = 0; n < DN_N; n++) {
      re += x[n] * dnCos[idx];
      im -= x[n] * dnSin[idx];
      idx = (idx + k) & (DN_N - 1);
    }
    mag[k] = sqrtf(re * re + im * im);
    if (k >= kMin && k <= kMax) sum += mag[k];
  }
  float avg = sum / (float)(kMax - kMin + 1);

  // Find local maxima clearly above the average; keep the strongest cnt
  float pkF[DN_MAX], pkM[DN_MAX];
  int np = 0;
  for (int k = kMin; k <= kMax; k++) {
    if (!(mag[k] > mag[k - 1] && mag[k] >= mag[k + 1])) continue;
    if (mag[k] < 2.0f * avg) continue;
    float den = mag[k - 1] - 2.0f * mag[k] + mag[k + 1];
    float d = (den != 0.0f) ? 0.5f * (mag[k - 1] - mag[k + 1]) / den : 0.0f;   // parabolic interpolation
    if (d > 0.5f) d = 0.5f;
    if (d < -0.5f) d = -0.5f;
    float f = ((float)k + d) * binHz;
    if (np < cnt) {
      pkF[np] = f; pkM[np] = mag[k]; np++;
    } else {
      int w = 0;
      for (int i = 1; i < np; i++) if (pkM[i] < pkM[w]) w = i;
      if (mag[k] > pkM[w]) { pkF[w] = f; pkM[w] = mag[k]; }
    }
  }
  if (np == 0) return;                          // no clear peak: notch filters stay where they are

  // sort by frequency so each notch follows "its" peak
  for (int i = 0; i < np; i++)
    for (int j = i + 1; j < np; j++)
      if (pkF[j] < pkF[i]) { float t = pkF[i]; pkF[i] = pkF[j]; pkF[j] = t; }

#if WOVFC_TEENSY
  for (int i = 0; i < np; i++) {
    float f = pkF[i];
    if (f < dynMin) f = dynMin;
    if (f > dynMax) f = dynMax;
    float& cur = dnFreq[axis][i];
    if (cur <= 0.0f) {
      cur = f;
      biquadReset(dnFilt[axis][i]);
    } else {
      cur += 0.4f * (f - cur);                  // track smoothly
    }
    biquadSetNotch(dnFilt[axis][i], cur, dynQ);
  }
#else
  portENTER_CRITICAL(&dnMux);
  for (int i = 0; i < np; i++) dnRes[axis].f[i] = pkF[i];
  dnRes[axis].n = (uint8_t)np;
  dnRes[axis].gen = gen;
  dnRes[axis].seq++;
  portEXIT_CRITICAL(&dnMux);
#endif
}

#if WOVFC_TEENSY
uint32_t loopCount = 0;                  // counts the control loops; spreads the analyses over different passes
#else
uint32_t loopCount = 0;                  // counts the control loops
#endif

#if WOVFC_TEENSY
static void dynNotchUpdate()
#else
// Control loop (core 1): take over new peaks from the background task and move the notch filters
static void IRAM_ATTR dynNotchUpdate()
#endif
{
  if (dynCount < 0.5f) return;
#if WOVFC_TEENSY
  if ((loopCount % 10) != 0) return;           // pass 0, 10, 20 ...
  dynNotchAnalyze(dnAxis);
  dnAxis = (dnAxis + 1) % 3;
#else
  int cnt = (int)(dynCount + 0.5f);
  if (cnt > DN_MAX) cnt = DN_MAX;
  for (int axis = 0; axis < 3; axis++) {
    float pk[DN_MAX];
    int np = 0;
    bool fresh = false;
    portENTER_CRITICAL(&dnMux);
    if (dnRes[axis].seq != dnSeen[axis]) {
      dnSeen[axis] = dnRes[axis].seq;
      if (dnRes[axis].gen == dnGen) {
        np = dnRes[axis].n;
        for (int i = 0; i < np && i < DN_MAX; i++) pk[i] = dnRes[axis].f[i];
        fresh = true;
      }
    }
    portEXIT_CRITICAL(&dnMux);
    if (!fresh) continue;
    if (np > cnt) np = cnt;
    for (int i = 0; i < np; i++) {
      float f = pk[i];
      if (f < dynMin) f = dynMin;
      if (f > dynMax) f = dynMax;
      float& cur = dnFreq[axis][i];
      if (cur <= 0.0f) {
        cur = f;
        biquadReset(dnFilt[axis][i]);
      } else {
        cur += 0.4f * (f - cur);                  // track smoothly
      }
      biquadSetNotch(dnFilt[axis][i], cur, dynQ);
    }
  }
#endif
}

// ---- Gyro spectrum for the flight statistics ----
// Same windowing and DFT as the dynamic notch, but independent of it and averaged over the whole flight.
// Signal 0 = raw (after offset, before all filters), signal 1 = after the gyro filter chain. Both in sensor frame.
const int SP_K0 = 1;                       // first bin:  1 * 7.8125 Hz = 7.8 Hz (PID oscillations, propwash)
const int SP_BINS = 58;                    // last bin:  58 * 7.8125 Hz = 453 Hz
float    spBuf[2][3][DN_N];
volatile int  spIdx = 0;
volatile bool spFull = false;
double   spPow[2][3][SP_BINS];             // sum of power per bin (written by core 0 only)
uint32_t spCnt[2][3];                      // number of averaged spectra
int      spJob = 0;                        // round robin: 6 spectra (2 signals x 3 axes)
uint32_t spTick = 0;
volatile bool spActive = false;            // set in statsUpdate: average only in flight
volatile bool spResetReq = false;          // reset requested by core 1, done by core 0

static inline void IRAM_ATTR spectrumPush(const float raw[3], const float filt[3]) {
  for (int a = 0; a < 3; a++) {
    spBuf[0][a][spIdx] = raw[a];
    spBuf[1][a][spIdx] = filt[a];
  }
  spIdx = (spIdx + 1) & (DN_N - 1);
  if (spIdx == 0) spFull = true;
}

#if WOVFC_TEENSY
static void spectrumReset()
#else
static TaskHandle_t anaTaskH = nullptr;    // background task on core 0 (section 4b)

static void spectrumResetNow()
#endif
{
  memset(spPow, 0, sizeof(spPow));
  memset(spCnt, 0, sizeof(spCnt));
}
#if !WOVFC_TEENSY
static void spectrumReset() {                  // core 1: the task does it (it is the only writer of spPow)
  if (anaTaskH) spResetReq = true; else spectrumResetNow();
}
#endif

#if WOVFC_TEENSY
// One spectrum every 10 control loops (approx. 15-30 us). Each of the 6 spectra is thus averaged every 60 ms.
#else
// Core 0: one spectrum every 10 ms. Each of the 6 spectra is thus averaged every 60 ms.
#endif
static void spectrumUpdate() {
  if (!spActive || !spFull || !dnTablesOk) return;
#if WOVFC_TEENSY
  if ((loopCount % 10) != 5) return;           // pass 5, 15, 25 ... (never together with the notch analysis)
#endif
  int sig = spJob / 3, a = spJob % 3;
  spJob = (spJob + 1) % 6;
  float x[DN_N];
#if !WOVFC_TEENSY
  const int i0 = spIdx;
  for (int n = 0; n < DN_N; n++) x[n] = spBuf[sig][a][(i0 + n) & (DN_N - 1)];
#endif
  float mean = 0;
#if WOVFC_TEENSY
  for (int n = 0; n < DN_N; n++) mean += spBuf[sig][a][(spIdx + n) & (DN_N - 1)];
#else
  for (int n = 0; n < DN_N; n++) mean += x[n];
#endif
  mean /= DN_N;
#if WOVFC_TEENSY
  for (int n = 0; n < DN_N; n++) x[n] = (spBuf[sig][a][(spIdx + n) & (DN_N - 1)] - mean) * dnWin[n];
#else
  for (int n = 0; n < DN_N; n++) x[n] = (x[n] - mean) * dnWin[n];
  float pw[SP_BINS];
#endif
  for (int b = 0; b < SP_BINS; b++) {
    int k = SP_K0 + b;
    float re = 0, im = 0;
    int idx = 0;
    for (int n = 0; n < DN_N; n++) {
      re += x[n] * dnCos[idx];
      im -= x[n] * dnSin[idx];
      idx = (idx + k) & (DN_N - 1);
    }
#if WOVFC_TEENSY
    spPow[sig][a][b] += (double)(re * re + im * im);
#else
    pw[b] = re * re + im * im;
#endif
  }
#if !WOVFC_TEENSY
  for (int b = 0; b < SP_BINS; b++) spPow[sig][a][b] += (double)pw[b];
#endif
  spCnt[sig][a]++;
}

// Spectrum lines: FP,<signal 0 raw|1 filtered>,<axis>,<first bin>,<Hz per bin>,<number of averages>,<values ...>
const int SP_PER_LINE = 12;
const int SP_LINES_PER = (SP_BINS + SP_PER_LINE - 1) / SP_PER_LINE;   // 5 lines per spectrum
const int SP_LINES_TOTAL = 6 * SP_LINES_PER;
// Step response lines: FR,<axis>,<windows>,<first ms>,<values ...>
const int SR_PER_LINE = 12;
const int SR_LINES_PER = (300 + SR_PER_LINE - 1) / SR_PER_LINE;    // 25 lines per axis
const int PUMP_LINES_TOTAL = SP_LINES_TOTAL + 3 * SR_LINES_PER;

// Averaged amplitude of a bin in deg/s (a sine with amplitude A gives |X| = A * N / 4 with a Hann window)
static float spectrumAmp(int sig, int a, int b) {
  if (spCnt[sig][a] == 0) return 0.0f;
  return (float)(sqrt(spPow[sig][a][b] / spCnt[sig][a]) * 4.0 / DN_N);
}

// ---- Step response (PID analysis) ----
// Welch method: setpoint x and actual y are decomposed by FFT in 1024 ms windows (Hann, 50 % overlap),
// Sxx = sum |X|^2 and Sxy = sum conj(X)*Y are accumulated per frequency. On request the frequency response
// H = Sxy / (Sxx + damping) is formed, transformed back into the time domain (impulse response) and integrated
// (step response). A perfectly tracking quad would show a step from 0 to 1 without delay.
const int   SR_N = 1024;                   // window length = 1024 ms at 1 kHz (longer windows = more accurate final value)
const int   SR_HOP = 512;                  // a new window every 512 ms
const int   SR_BINS = SR_N / 2 + 1;
const int   SR_OUT = 300;                  // step response output 0..299 ms
const float SR_MIN_STD = 20.0f;            // window counts only with clear stick movement (setpoint spread >= 20 deg/s)
const float SR_REG = 0.01f;                // damping of the division (fraction of mean Sxx), against noise at barely excited frequencies

#ifndef DMAMEM
#define DMAMEM
#endif
// The large buffers live in the Teensy's second RAM block (DMAMEM), the fast block stays free for the controller
DMAMEM float srHistSp[3][SR_N];          // ring buffer setpoint (vehicle frame, deg/s)
DMAMEM float srHistGy[3][SR_N];          // ring buffer actual
int      srIdx = 0;
uint32_t srFly = 0;                        // this many uninterrupted passes in flight
int      srHopCnt = 0;
DMAMEM float srSnapSp[3][SR_N];          // frozen window, processed in partial steps
DMAMEM float srSnapGy[3][SR_N];
int8_t   srJobAxis = -1;                   // axis in progress (-1 = nothing to do)
#if WOVFC_TEENSY
uint8_t  srJobPhase = 0;                   // 0..3, see srProcess
uint8_t  srJobMask = 0;                    // axes still pending for the current window
#else
uint8_t  srJobPhase = 0;                   // (Teensy only)
volatile uint8_t srJobMask = 0;            // axes still pending for the current window (set by core 1, cleared by core 0)
volatile bool srResetReq = false;          // reset requested by core 1, done by core 0
volatile bool srStepsReq = false;          // step response computation requested (core 1 -> core 0)
volatile bool srStepsDone = true;          // srStep[] is up to date
uint32_t srStepsReqMs = 0;
#endif
double   srSxx[3][SR_BINS], srSxyRe[3][SR_BINS], srSxyIm[3][SR_BINS];
uint32_t srWin[3];                         // number of used windows per axis
float    srCos[SR_N / 2], srSin[SR_N / 2], srHann[SR_N];
bool     srTablesOk = false;
float    srXr[SR_N], srXi[SR_N], srYr[SR_N], srYi[SR_N];
float    srStep[3][SR_OUT];
float    srWinCorr[SR_OUT];                // autocorrelation of the window (correction of the estimate)

static void srTables() {
  for (int k = 0; k < SR_N / 2; k++) {
    srCos[k] = cosf(2.0f * PI * k / SR_N);
    srSin[k] = sinf(2.0f * PI * k / SR_N);
  }
  for (int n = 0; n < SR_N; n++) srHann[n] = 0.5f - 0.5f * cosf(2.0f * PI * n / (SR_N - 1));
  double e = 0;
  for (int n = 0; n < SR_N; n++) e += (double)srHann[n] * srHann[n];
  for (int t = 0; t < SR_OUT; t++) {                // normalised autocorrelation of the window
    double c = 0;
    for (int n = 0; n + t < SR_N; n++) c += (double)srHann[n] * srHann[n + t];
    srWinCorr[t] = (float)(c / e);
  }
  srTablesOk = true;
}

// Complex radix-2 FFT of length SR_N, in place. inverse = true: backward direction (without 1/N).
// part: 0 = bit reversal + first half of the stages, 1 = second half, -1 = everything at once.
// This way one FFT can be spread over two control loops.
static void srFft(float* re, float* im, bool inverse, int part) {
  const int n = SR_N;
  const int LOG2N = 10;                            // 2^10 = 1024
  const int split = 1 << (LOG2N / 2);              // stages with len <= 32 in part 0 (+ bit reversal), from 64 on in part 1
  if (part != 1) {
    for (int i = 1, j = 0; i < n; i++) {
      int bit = n >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) {
        float t = re[i]; re[i] = re[j]; re[j] = t;
        t = im[i]; im[i] = im[j]; im[j] = t;
      }
    }
  }
  int lenFrom = (part == 1) ? split * 2 : 2;
  int lenTo = (part == 0) ? split : n;
  for (int len = lenFrom; len <= lenTo; len <<= 1) {
    int half = len >> 1, step = n / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < half; k++) {
        float wr = srCos[k * step];
        float wi = inverse ? srSin[k * step] : -srSin[k * step];
        int a = i + k, b = a + half;
        float vr = re[b] * wr - im[b] * wi;
        float vi = re[b] * wi + im[b] * wr;
        re[b] = re[a] - vr; im[b] = im[a] - vi;
        re[a] += vr;        im[a] += vi;
      }
    }
  }
}

#if WOVFC_TEENSY
static void srReset()
#else
static void srResetNow()                     // core 0 (or core 1 before the task runs)
#endif
{
  memset(srSxx, 0, sizeof(srSxx));
  memset(srSxyRe, 0, sizeof(srSxyRe));
  memset(srSxyIm, 0, sizeof(srSxyIm));
  memset(srWin, 0, sizeof(srWin));
  memset(srStep, 0, sizeof(srStep));
#if WOVFC_TEENSY
  srFly = 0;
#endif
  srJobMask = 0;
  srJobAxis = -1;
}
#if !WOVFC_TEENSY
static void srReset() {
  srFly = 0;
  if (anaTaskH) srResetReq = true; else srResetNow();
}
#endif

// Every control loop: record setpoint and actual, freeze a window every 512 ms
static void srRecord(bool flying) {
  for (int a = 0; a < 3; a++) {
    srHistSp[a][srIdx] = rateSp[a];
    srHistGy[a][srIdx] = gyroB[a];
  }
  srIdx = (srIdx + 1) & (SR_N - 1);
  srFly = flying ? srFly + 1 : 0;
  if (++srHopCnt < SR_HOP) return;
  srHopCnt = 0;
  if (srFly < (uint32_t)SR_N || srJobMask != 0) return;   // window must lie entirely in flight, previous work finished
  for (int a = 0; a < 3; a++)
    for (int n = 0; n < SR_N; n++) {
      int i = (srIdx + n) & (SR_N - 1);                    // chronological: oldest sample first
      srSnapSp[a][n] = srHistSp[a][i];
      srSnapGy[a][n] = srHistGy[a][i];
    }
  srJobMask = 7;
}

// Load window (subtract mean, Hann) into re/im; returns the spread of the original
static float srLoad(const float* src, float* re, float* im) {
  float mean = 0;
  for (int n = 0; n < SR_N; n++) mean += src[n];
  mean /= SR_N;
  float var = 0;
  for (int n = 0; n < SR_N; n++) {
    float d = src[n] - mean;
    var += d * d;
    re[n] = d * srHann[n];
    im[n] = 0.0f;
  }
  return sqrtf(var / SR_N);
}

#if WOVFC_TEENSY
// In passes 2, 3, 7 and 8 (of 10): one half of a 1024-point FFT each
// Phase 0: load setpoint + FFT part 0, 1: setpoint FFT part 1, 2: load actual + FFT part 0, 3: actual FFT part 1 + accumulate
#else
// Core 0: process a frozen window completely (all three axes, two 1024-point FFTs each, a few ms)
#endif
static void srProcess() {
  if (srJobMask == 0 || !srTablesOk) return;
#if WOVFC_TEENSY
  uint32_t ph = loopCount % 10;
  if (ph != 2 && ph != 3 && ph != 7 && ph != 8) return;
  if (srJobAxis < 0) {
    for (int a = 0; a < 3; a++) if (srJobMask & (1 << a)) { srJobAxis = a; break; }
    srJobPhase = 0;
  }
  int a = srJobAxis;
  if (srJobPhase == 0) {
    float sd = srLoad(srSnapSp[a], srXr, srXi);
    if (sd < SR_MIN_STD) {                      // too little stick movement: discard window for this axis
      srJobMask &= ~(1 << a);
      srJobAxis = -1;
      return;
    }
    srFft(srXr, srXi, false, 0);
    srJobPhase = 1;
    return;
  }
  if (srJobPhase == 1) { srFft(srXr, srXi, false, 1); srJobPhase = 2; return; }
  if (srJobPhase == 2) { srLoad(srSnapGy[a], srYr, srYi); srFft(srYr, srYi, false, 0); srJobPhase = 3; return; }
  srFft(srYr, srYi, false, 1);
  for (int k = 0; k < SR_BINS; k++) {
    srSxx[a][k]   += (double)srXr[k] * srXr[k] + (double)srXi[k] * srXi[k];
    srSxyRe[a][k] += (double)srXr[k] * srYr[k] + (double)srXi[k] * srYi[k];   // conj(X) * Y
    srSxyIm[a][k] += (double)srXr[k] * srYi[k] - (double)srXi[k] * srYr[k];
  }
  srWin[a]++;
  srJobMask &= ~(1 << a);
  srJobAxis = -1;
#else
  for (int a = 0; a < 3; a++) {
    if (!(srJobMask & (1 << a))) continue;
    if (srResetReq) break;                      // a reset came in meanwhile: drop this window
    float sd = srLoad(srSnapSp[a], srXr, srXi);
    if (sd < SR_MIN_STD) continue;              // too little stick movement: discard window for this axis
    srFft(srXr, srXi, false, -1);
    srLoad(srSnapGy[a], srYr, srYi);
    srFft(srYr, srYi, false, -1);
    for (int k = 0; k < SR_BINS; k++) {
      srSxx[a][k]   += (double)srXr[k] * srXr[k] + (double)srXi[k] * srXi[k];
      srSxyRe[a][k] += (double)srXr[k] * srYr[k] + (double)srXi[k] * srYi[k];   // conj(X) * Y
      srSxyIm[a][k] += (double)srXr[k] * srYi[k] - (double)srXi[k] * srYr[k];
    }
    srWin[a]++;
  }
  srJobMask = 0;                                // the control loop may freeze the next window
}

// Step response for "stats" / "statsraw": computed by the background task (core 0), the control loop only asks
// for it and waits for srStepsDone before it sends the FR lines.
static void srComputeSteps();
static void srStepsRequest() {
  srStepsReqMs = millis();
  if (!anaTaskH) { srComputeSteps(); srStepsDone = true; return; }
  srStepsDone = false;
  srStepsReq = true;
}
// Waits (disarmed only, never in flight) until the step response is ready; true = ready
static bool srStepsWait(uint32_t maxMs) {
  uint32_t t0 = millis();
  while (!srStepsDone && (uint32_t)(millis() - t0) < maxMs) { linkService(); delay(1); }
  return srStepsDone;
#endif
}

#if WOVFC_TEENSY
// Compute the step response from the accumulated spectra (on request, not in the timing-critical part)
#else
// Compute the step response from the accumulated spectra (on request, background task)
#endif
static void srComputeSteps() {
  if (!srTablesOk) srTables();
  for (int a = 0; a < 3; a++) {
    if (srWin[a] == 0) { for (int n = 0; n < SR_OUT; n++) srStep[a][n] = 0; continue; }
    double mean = 0;
    for (int k = 1; k < SR_BINS; k++) mean += srSxx[a][k];
    mean /= (SR_BINS - 1);
    double lam = SR_REG * mean;
    for (int k = 0; k < SR_BINS; k++) {
      double d = srSxx[a][k] + lam;
      srXr[k] = (float)(srSxyRe[a][k] / d);
      srXi[k] = (float)(srSxyIm[a][k] / d);
    }
    // DC component is lost by subtracting the mean: take it from the lowest frequency (approx. 2 Hz)
    srXr[0] = srXr[1];
    srXi[0] = 0.0f;
    srXi[SR_N / 2] = 0.0f;
    for (int k = SR_N / 2 + 1; k < SR_N; k++) {      // complete conjugate-symmetrically -> real impulse response
      srXr[k] = srXr[SR_N - k];
      srXi[k] = -srXi[SR_N - k];
    }
    srFft(srXr, srXi, true, -1);
    // Window correction: the estimated impulse response is attenuated by the normalised autocorrelation of the
    // Hann window c(t) (later parts more strongly). Dividing by c(t) cancels this again.
    float acc = 0;
    for (int n = 0; n < SR_OUT; n++) {
      acc += srXr[n] / SR_N / srWinCorr[n];
      srStep[a][n] = acc;
    }
  }
}

// Key figures of a step response: peak, time of peak, 50 % time (delay), final value (150..250 ms)
static void srMetrics(int a, float& peak, int& tPeak, int& t50, float& fin) {
  peak = 0; tPeak = 0; t50 = -1; fin = 0;
  for (int n = 0; n < 250; n++) {
    if (srStep[a][n] > peak) { peak = srStep[a][n]; tPeak = n; }
    if (t50 < 0 && srStep[a][n] >= 0.5f) t50 = n;
  }
  for (int n = 150; n < 250; n++) fin += srStep[a][n];
  fin /= 100.0f;
}

// Re-initialise all filters from the parameters (at startup and on every filter parameter change)
static void updateFilterCoeffs() {
  if (!dnTablesOk) dynNotchTables();
  if (!srTablesOk) srTables();
  aAcc = lpfAlpha(fltAcc);
  for (int a = 0; a < 3; a++) {
    lpfSetup(gyroLpf1[a], fltGyro, (int)(fltGyroType + 0.5f));
    lpfSetup(gyroLpf2[a], fltGyro2, 0);
    notchSetup(gyroNotch1[a], ntcG1Hz, ntcG1Cut);
    notchSetup(gyroNotch2[a], ntcG2Hz, ntcG2Cut);
    lpfSetup(dtermLpf1[a], fltDterm, (int)(fltDtermType + 0.5f));
    lpfSetup(dtermLpf2[a], fltDterm2, 0);
    notchSetup(dtermNotch[a], ntcDHz, ntcDCut);
    lpfSetup(fwDtLpf1[a], fltDterm, (int)(fltDtermType + 0.5f));
    lpfSetup(fwDtLpf2[a], fltDterm2, 0);
    notchSetup(fwDtNotch[a], ntcDHz, ntcDCut);
  }
  bool yOn = fltYaw > 0.0f;
  if (yOn && !yawPLpfOn) { yawPLpf.s = 0; fwYawPLpf.s = 0; }
  yawPLpfOn = yOn;
  if (yOn) yawPLpf.k = fwYawPLpf.k = lpfAlpha(fltYaw > F_LIMIT ? F_LIMIT : fltYaw);
  // dynamic notch: restart when count/range changes
  static float lastCnt = -1, lastMin = -1, lastMax = -1;
  if (dynCount != lastCnt || dynMin != lastMin || dynMax != lastMax) {
    dynNotchReset();
    lastCnt = dynCount; lastMin = dynMin; lastMax = dynMax;
  } else {
    for (int a = 0; a < 3; a++)                 // only Q changed: update coefficients
      for (int i = 0; i < DN_MAX; i++)
        if (dnFreq[a][i] > 0.0f) biquadSetNotch(dnFilt[a][i], dnFreq[a][i], dynQ);
  }
}

static void filtersReset() {
  for (int a = 0; a < 3; a++) {
    lpfReset(gyroLpf1[a]); lpfReset(gyroLpf2[a]);
    biquadReset(gyroNotch1[a].bq); biquadReset(gyroNotch2[a].bq);
    lpfReset(dtermLpf1[a]); lpfReset(dtermLpf2[a]);
    biquadReset(dtermNotch[a].bq);
    lpfReset(fwDtLpf1[a]); lpfReset(fwDtLpf2[a]);
    biquadReset(fwDtNotch[a].bq);
  }
  yawPLpf.s = 0;
  fwYawPLpf.s = 0;
  dynNotchReset();
}

// Gyro filter chain of one axis (sensor frame)
static inline float IRAM_ATTR gyroFilter(int a, float x) {
  x = dynNotchApply(a, x);
  x = notchApply(gyroNotch1[a], x);
  x = notchApply(gyroNotch2[a], x);
  x = lpfApply(gyroLpf1[a], x);
  x = lpfApply(gyroLpf2[a], x);
  return x;
}

static void mul3(const float A[3][3], const float B[3][3], float C[3][3]) {
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
}

// Builds the rotation matrix sensor -> vehicle from the three mounting angles.
static void buildMountMatrix(float rollDeg, float pitchDeg, float yawDeg) {
  float r = rollDeg * DEG2RAD;    // Rx(+r)
  float p = pitchDeg * DEG2RAD;   // Ry(-p)  (pitch "nose up" is negative about the left Y axis)
  float y = yawDeg * DEG2RAD;     // Rz(-y)  (clockwise is negative about the upward Z axis)
  float cr = cosf(r), sr = sinf(r);
  float cp = cosf(p), sp = sinf(p);
  float cy = cosf(y), sy = sinf(y);
  float Rx[3][3] = { {1, 0, 0}, {0, cr, -sr}, {0, sr, cr} };
  float Ry[3][3] = { {cp, 0, -sp}, {0, 1, 0}, {sp, 0, cp} };
  float Rz[3][3] = { {cy, sy, 0}, {-sy, cy, 0}, {0, 0, 1} };
  float T[3][3];
  mul3(Rz, Ry, T);
  mul3(T, Rx, mountBase);
}

// Total rotation sensor -> vehicle = level trim * mounting orientation.
// The trim rotates (roll, then pitch) the residual deviation measured in the target attitude back to zero.
static void updateMount() {
  buildMountMatrix(imuRoll, imuPitch, imuYaw);
  float r = trimRoll * DEG2RAD;
  float p = trimPitch * DEG2RAD;
  float cr = cosf(r), sr = sinf(r);
  float cp = cosf(p), sp = sinf(p);
  float Rx[3][3] = { {1, 0, 0}, {0, cr, -sr}, {0, sr, cr} };
  float Ry[3][3] = { {cp, 0, sp}, {0, 1, 0}, {-sp, 0, cp} };
  float T[3][3];
  mul3(Ry, Rx, T);
  mul3(T, mountBase, mountR);
}

static void IRAM_ATTR applyMount(const float in[3], float out[3]) {
  for (int i = 0; i < 3; i++) {
    out[i] = mountR[i][0] * in[0] + mountR[i][1] * in[1] + mountR[i][2] * in[2];
  }
}

// =====================================================================
// 5. MPU6050
// =====================================================================

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static int mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

static bool mpuInit() {
#if WOVFC_TEENSY
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
#else
  Wire.begin(PIN_SDA, PIN_SCL, I2C_CLOCK_HZ);
  Wire.setTimeOut(3);            // ms: a missing sensor must not stall the control loop
#endif
  delay(50);
  int who = mpuReadReg(0x75);
  logAll("I,MPU6050 WHO_AM_I = 0x%X\n", who);
  if (who < 0) return false;
  mpuWrite(0x6B, 0x80);          // reset
  delay(100);
  if (!mpuWrite(0x6B, 0x01)) return false;   // wake up, clock = PLL with X gyro
  delay(10);
  mpuWrite(0x19, 0x00);          // sample rate divider 0 -> 1 kHz
  mpuWrite(0x1A, MPU_DLPF_CFG);  // hardware lowpass
  mpuWrite(0x1B, 0x10);          // gyro +-1000 deg/s
  mpuWrite(0x1C, 0x10);          // accel +-8 g
  delay(10);
  return true;
}

#if WOVFC_TEENSY
// Reads acceleration and gyro (sensor frame, scaled, offset not yet removed).
static bool readSensorScaled(float g[3], float a[3])
#else
// Reads acceleration and gyro directly over I2C (sensor frame, scaled, offset not yet removed). Blocks for the
// whole transfer (about 0.6 ms at 400 kHz with the ESP32 I2C driver). After the start only the IMU task calls it.
static bool i2cReadSensor(float g[3], float a[3])
#endif
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  a[0] = raw[0] / ACC_LSB;
  a[1] = raw[1] / ACC_LSB;
  a[2] = raw[2] / ACC_LSB;
  g[0] = raw[4] / GYRO_LSB;
  g[1] = raw[5] / GYRO_LSB;
  g[2] = raw[6] / GYRO_LSB;
  return true;
}

#if WOVFC_TEENSY
// Teensy: the I2C read runs inside the control loop; there is no IMU task ("looptime" says so)
static const bool imuTaskOn = false;
static uint32_t imuI2cMaxUs = 0, imuI2cSum = 0, imuI2cN = 0, imuLate = 0;
#else
// ---- IMU reader task on core 0 ----
// The I2C read takes about 0.6 ms and would block the control loop. So a task on core 0 does it: at the start
// of each pass the control loop takes the sample read during the previous millisecond and starts the next read
// (pipelined, one sample of latency). The I2C driver waits for interrupts, core 0 stays free for the analyses.
static TaskHandle_t imuTaskH = nullptr;
static portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool imuTaskOn = false;
static volatile bool imuBusy = false;            // read requested and not finished yet
static volatile uint32_t imuSeq = 0;             // +1 per finished read (ok or failed)
static float imuG[3], imuA[3];                   // last good sample (imuMux)
static bool  imuLastOk = false;                  // result of the last read (imuMux)
static volatile uint32_t imuI2cUs = 0, imuI2cMaxUs = 0, imuI2cSum = 0, imuI2cN = 0;   // I2C time on core 0
static uint32_t imuSeen = 0;                     // control loop: last sample taken over
static uint32_t imuLate = 0;                     // control loop: passes without a new sample

static void imuTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    float g[3], a[3];
    uint32_t t0 = micros();
    bool ok = i2cReadSensor(g, a);
    uint32_t d = micros() - t0;
    portENTER_CRITICAL(&imuMux);
    if (ok) for (int i = 0; i < 3; i++) { imuG[i] = g[i]; imuA[i] = a[i]; }
    imuLastOk = ok;
    imuSeq = imuSeq + 1;
    imuBusy = false;
    portEXIT_CRITICAL(&imuMux);
    imuI2cUs = d;
    if (d > imuI2cMaxUs) imuI2cMaxUs = d;
    imuI2cSum = imuI2cSum + d;
    imuI2cN = imuI2cN + 1;
  }
}

static void IRAM_ATTR imuRequest() {                       // start the next read (nothing if one is still running)
  if (!imuTaskOn || imuBusy) return;
  imuBusy = true;
  xTaskNotifyGive(imuTaskH);
}

// Takes over a finished read: 1 = new sample, 0 = none finished since the last call, -1 = read failed
static int IRAM_ATTR imuTake(float g[3], float a[3]) {
  int r;
  portENTER_CRITICAL(&imuMux);
  if (imuSeq == imuSeen) r = 0;
  else {
    imuSeen = imuSeq;
    r = imuLastOk ? 1 : -1;
    if (r > 0) for (int i = 0; i < 3; i++) { g[i] = imuG[i]; a[i] = imuA[i]; }
  }
  portEXIT_CRITICAL(&imuMux);
  return r;
}

static void imuTaskStart() {
  if (imuTaskH) return;
  if (xTaskCreatePinnedToCore(imuTask, "wovImu", 4096, nullptr, 10, &imuTaskH, 0) != pdPASS) {
    imuTaskH = nullptr;
    logAll("I,ERROR: IMU task on core 0 not started, the IMU is read in the control loop\n");
    return;
  }
  imuTaskOn = true;
  imuRequest();
}

// One fresh sample, waiting for it (calibration, level). Direct read before the IMU task runs.
static bool readSensorScaled(float g[3], float a[3]) {
  if (!imuTaskOn) return i2cReadSensor(g, a);
  uint32_t t = micros();
  for (;;) {
    imuRequest();
    int r = imuTake(g, a);
    if (r != 0) return r > 0;
    if ((uint32_t)(micros() - t) > 5000) return false;
  }
}

#endif
// =====================================================================
// 6. ATTITUDE ESTIMATION (Mahony filter, quaternion)
// =====================================================================

// gx,gy,gz in rad/s;  ax,ay,az in g (vehicle frame)
static void IRAM_ATTR mahonyUpdate(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float nrm = sqrtf(ax * ax + ay * ay + az * az);
  if (nrm > 0.3f) {
    // only fully trust the acceleration when it is close to 1 g (no hard manoeuvring/vibration)
    float w = 1.0f - fabsf(nrm - 1.0f) / 0.3f;
    if (w < 0.0f) w = 0.0f;
    ax /= nrm; ay /= nrm; az /= nrm;
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    float ex = ay * vz - az * vy;
    float ey = az * vx - ax * vz;
    float ez = ax * vy - ay * vx;
    gx += mahonyKp * w * ex;
    gy += mahonyKp * w * ey;
    gz += mahonyKp * w * ez;
  }
  float h = 0.5f * dt;
  gx *= h; gy *= h; gz *= h;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += ( qa * gx + qc * gz - q3 * gy);
  q2 += ( qa * gy - qb * gz + q3 * gx);
  q3 += ( qa * gz + qb * gy - qc * gx);
  float n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

static float IRAM_ATTR asinClamped(float s) {
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  return asinf(s);
}

// Euler angles of the control frame. Control frame = vehicle frame rotated by -trAngle about the pitch axis
// (Y), i.e. q_c = q * q_tilt with q_tilt = (cos(a/2), 0, -sin(a/2), 0). With the vehicle pitched forward by
// exactly trAngle the control frame is level. Without transition (trAngle = 0) q_c = q.
static void IRAM_ATTR updateEuler() {
  pitchBody = asinClamped(2.0f * (q0 * q2 - q3 * q1)) * RAD2DEG;
  static float lastTr = 0.0f, ch = 1.0f, sh = 0.0f;   // cos/sin only when the transition angle changes
  if (trAngle != lastTr) {
    lastTr = trAngle;
    float h = 0.5f * trAngle * DEG2RAD;
    ch = cosf(h); sh = sinf(h);
  }
  float a0 = q0 * ch + q2 * sh;
  float a1 = q1 * ch + q3 * sh;
  float a2 = q2 * ch - q0 * sh;
  float a3 = q3 * ch - q1 * sh;
  roll_deg  = atan2f(2.0f * (a0 * a1 + a2 * a3), 1.0f - 2.0f * (a1 * a1 + a2 * a2)) * RAD2DEG;
  pitch_deg = asinClamped(2.0f * (a0 * a2 - a3 * a1)) * RAD2DEG;
  yaw_deg   = atan2f(2.0f * (a0 * a3 + a1 * a2), 1.0f - 2.0f * (a2 * a2 + a3 * a3)) * RAD2DEG;
}

// Compute the initial attitude (roll/pitch, yaw = 0) from the filtered acceleration aF.
static bool initAttitudeFromAcc() {
  float ab[3];
  applyMount(aF, ab);
  float nrm = sqrtf(ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]);
  if (nrm < 0.5f) return false;
  ab[0] /= nrm; ab[1] /= nrm; ab[2] /= nrm;
  float r = atan2f(ab[1], ab[2]);
  float p = atan2f(-ab[0], sqrtf(ab[1] * ab[1] + ab[2] * ab[2]));
  float cr = cosf(r * 0.5f), sr = sinf(r * 0.5f);
  float cp = cosf(p * 0.5f), sp = sinf(p * 0.5f);
  q0 = cr * cp;
  q1 = sr * cp;
  q2 = cr * sp;
  q3 = -sr * sp;
  updateEuler();
  return true;
}

// Per loop: read -> subtract offset -> filter (all in sensor frame) -> rotate into vehicle frame
static void IRAM_ATTR readImu() {
  float g[3], a[3];
#if WOVFC_TEENSY
  if (!readSensorScaled(g, a))
#else
  int r = imuTaskOn ? imuTake(g, a) : (i2cReadSensor(g, a) ? 1 : -1);
  imuRequest();                              // next read runs on core 0 while this pass is computed
  if (r == 0) { imuLate++; return; }         // read not finished in time: keep the last values
  if (r < 0)
#endif
  {
    imuFailCount++;
    imuError = (imuFailCount > 5);
    return;                                  // keep last values
  }
  imuFailCount = 0;
  imuError = false;
  for (int i = 0; i < 3; i++) g[i] -= gyroOff[i];
  dynNotchPush(g);                               // raw data for the frequency analysis
  for (int i = 0; i < 3; i++) {
    gF[i] = gyroFilter(i, g[i]);
    aF[i] += aAcc * (a[i] - aF[i]);
  }
  spectrumPush(g, gF);                           // for the spectrum in the flight statistics
  applyMount(gF, gyroB);
  applyMount(aF, accB);
}

// Determine gyro offset (keep vehicle still) and compute initial attitude
static bool calibrateImu() {
  const int N = 2000;
  for (int attempt = 1; attempt <= 5; attempt++) {
    float sg[3] = {0, 0, 0}, sa[3] = {0, 0, 0};
    float gmin[3] = {1e9f, 1e9f, 1e9f}, gmax[3] = { -1e9f, -1e9f, -1e9f};
    int n = 0;
    uint32_t t = micros();
    for (int i = 0; i < N; i++) {
      while ((uint32_t)(micros() - t) < 1000) {}
      t += 1000;
      if ((i & 63) == 0) espHeartbeat();
      motorsKeepAlive();
      linkService();
      float g[3], a[3];
      if (!readSensorScaled(g, a)) continue;
      for (int k = 0; k < 3; k++) {
        sg[k] += g[k];
        sa[k] += a[k];
        if (g[k] < gmin[k]) gmin[k] = g[k];
        if (g[k] > gmax[k]) gmax[k] = g[k];
      }
      n++;
    }
    if (n < N / 2) return false;             // sensor does not respond reliably
    bool still = true;
    for (int k = 0; k < 3; k++) {
      if ((gmax[k] - gmin[k]) > 6.0f) still = false;
    }
    if (still) {
      for (int k = 0; k < 3; k++) {
        gyroOff[k] = sg[k] / n;
        aF[k] = sa[k] / n;
        gF[k] = 0;
      }
      filtersReset();
      if (!initAttitudeFromAcc()) return false;
      logAll("I,Gyro-Offset (deg/s): %.3f %.3f %.3f\n", gyroOff[0], gyroOff[1], gyroOff[2]);
      return true;
    }
    logAll("I,Calibration: movement detected, new attempt ...\n");
  }
  return false;
}

// Holds still and averages the acceleration in the SENSOR frame over 0.5 s (unit: g).
// Returns: 0 = ok, 1 = sensor error, 2 = movement detected. Used by "level" and "imuacc".
static int measureStillAcc(float am[3]) {
  const int N = 500;
  float sa[3] = {0, 0, 0};
  float gmin[3] = {1e9f, 1e9f, 1e9f}, gmax[3] = { -1e9f, -1e9f, -1e9f};
  int n = 0;
  uint32_t t = micros();
  for (int i = 0; i < N; i++) {
    while ((uint32_t)(micros() - t) < 1000) {}
    t += 1000;
    if ((i & 63) == 0) espHeartbeat();
    motorsKeepAlive();
    linkService();
    float g[3], a[3];
    if (!readSensorScaled(g, a)) continue;
    for (int k = 0; k < 3; k++) {
      sa[k] += a[k];
      if (g[k] < gmin[k]) gmin[k] = g[k];
      if (g[k] > gmax[k]) gmax[k] = g[k];
    }
    n++;
  }
  if (n < N / 2) return 1;
  for (int k = 0; k < 3; k++) {
    if ((gmax[k] - gmin[k]) > 6.0f) return 2;
  }
  for (int k = 0; k < 3; k++) am[k] = sa[k] / n;
  return 0;
}

// Level calibration: hold the vehicle still in its target attitude. Measures the residual deviation of
// roll/pitch relative to the mounting orientation (imu_roll/imu_pitch/imu_yaw, without the old trim).
// Returns: 0 = ok, 1 = sensor error, 2 = movement detected, 3 = deviation too large
static int levelCalibrate(float* outRoll, float* outPitch) {
  float am[3], ab[3];
  int res = measureStillAcc(am);
  if (res != 0) return res;
  for (int i = 0; i < 3; i++) {
    ab[i] = mountBase[i][0] * am[0] + mountBase[i][1] * am[1] + mountBase[i][2] * am[2];
  }
  float nrm = sqrtf(ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]);
  if (nrm < 0.5f) return 1;
  ab[0] /= nrm; ab[1] /= nrm; ab[2] /= nrm;
  float r = atan2f(ab[1], ab[2]) * RAD2DEG;
  float p = atan2f(-ab[0], sqrtf(ab[1] * ab[1] + ab[2] * ab[2])) * RAD2DEG;
  if (fabsf(r) > 30.0f || fabsf(p) > 30.0f) return 3;
  *outRoll = r;
  *outPitch = p;
  return 0;
}

// =====================================================================
// 7. RECEIVER (SBUS or CRSF)
// =====================================================================

// 16 channels of 11 bits (SBUS and CRSF pack identically, least significant bit first) -> microseconds
static void decodeChannels11(const uint8_t* p) {
  uint32_t bits = 0;
  int nb = 0;
  int idx = 0;
  for (int c = 0; c < 16; c++) {
    while (nb < 11) {
      bits |= ((uint32_t)p[idx++]) << nb;
      nb += 8;
    }
    uint16_t v = (uint16_t)(bits & 0x7FF);
    bits >>= 11;
    nb -= 11;
    rc[c] = (uint16_t)(v * 0.625f + 880.0f);    // 172..1811 -> approx. 988..2012 us
  }
}

// ---- SBUS: 100000 baud, 8E2, inverted, 25-byte frames ----
// Reads bytes from the receiver and decodes complete frames. Returns true on a new frame.
static bool IRAM_ATTR sbusUpdate() {
  bool got = false;
  while (SBUS_SERIAL.available()) {
    uint8_t b = (uint8_t)SBUS_SERIAL.read();
    if (sbusIdx == 0 && b != 0x0F) continue;          // wait for header 0x0F
    sbusBuf[sbusIdx++] = b;
    if (sbusIdx == 25) {
      bool footerOk = (sbusBuf[24] == 0x00) || ((sbusBuf[24] & 0x0F) == 0x04);
      if (footerOk) {
        decodeChannels11(&sbusBuf[1]);
        sbusFailsafe = (sbusBuf[23] & 0x08) != 0;
        lastFrameMs = millis();
        sbusIdx = 0;
        got = true;
      } else {
        // wrong footer: search the buffer for the next header and continue
        int s = 0;
        for (int i = 1; i < 25; i++) {
          if (sbusBuf[i] == 0x0F) { s = i; break; }
        }
        if (s > 0) {
          for (int i = s; i < 25; i++) sbusBuf[i - s] = sbusBuf[i];
          sbusIdx = (uint8_t)(25 - s);
        } else {
          sbusIdx = 0;
        }
      }
    }
  }
  return got;
}

// ---- CRSF: 420000 baud, 8N1, not inverted ----
// Frame: [0xC8][length][type][payload ...][CRC8]; length counts type + payload + CRC.
// RC channels: type 0x16, length 24 (22 bytes payload). Other frames (e.g. link statistics) are ignored.
static uint8_t crsfCrc8(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// Drop the first byte in the buffer and resync from the next 0xC8
static void crsfResync() {
  int s = 0;
  for (int i = 1; i < crsfIdx; i++) {
    if (crsfBuf[i] == 0xC8) { s = i; break; }
  }
  if (s > 0) {
    memmove(crsfBuf, crsfBuf + s, crsfIdx - s);
    crsfIdx = (uint8_t)(crsfIdx - s);
  } else {
    crsfIdx = 0;
  }
}

static bool IRAM_ATTR crsfUpdate() {
  bool got = false;
  while (SBUS_SERIAL.available()) {
    uint8_t b = (uint8_t)SBUS_SERIAL.read();
    if (crsfIdx == 0) {
      if (b == 0xC8) crsfBuf[crsfIdx++] = b;          // address: flight controller
      continue;
    }
    crsfBuf[crsfIdx++] = b;
    while (crsfIdx >= 2) {
      uint8_t len = crsfBuf[1];
      if (len < 2 || len > 62) { crsfResync(); continue; }
      int total = len + 2;                            // address + length + (type .. CRC)
      if (crsfIdx < total) break;                     // frame not complete yet
      if (crsfCrc8(&crsfBuf[2], len - 1) == crsfBuf[total - 1]) {
        if (crsfBuf[2] == 0x16 && len == 24) {
          decodeChannels11(&crsfBuf[3]);
          sbusFailsafe = false;                       // CRSF has no failsafe flag: link loss = no frames
          lastFrameMs = millis();
          got = true;
        } else if (crsfBuf[2] == 0x14 && len >= 12) {  // link statistics: RSSI ant 1/2 (-dBm), LQ %, SNR, active antenna
          uint8_t r1 = crsfBuf[3], r2 = crsfBuf[4];
          crsfRssi = -(int16_t)(crsfBuf[7] ? r2 : r1);
          crsfLq = crsfBuf[5];
          crsfTxPow = crsfBuf[9];                    // uplink TX power (0 = 0 mW, 1 = 10, 2 = 25, 3 = 100, 4 = 500, ...)
          crsfSnr = (int8_t)crsfBuf[6];
          crsfLsMs = millis();
        }
        if (crsfIdx > total) {
          memmove(crsfBuf, crsfBuf + total, crsfIdx - total);
          crsfIdx = (uint8_t)(crsfIdx - total);
          if (crsfBuf[0] != 0xC8) crsfResync();
        } else {
          crsfIdx = 0;
        }
      } else {
        crsfResync();                                 // wrong CRC
      }
    }
  }
  return got;
}

// ---- Selection by parameter rx_proto ----
static bool IRAM_ATTR rxUpdate() {
  return (rxProto > 0.5f) ? crsfUpdate() : sbusUpdate();
}

// Restart the receiver port to match the protocol
static void rxBegin() {
  SBUS_SERIAL.end();
#if !WOVFC_TEENSY
  SBUS_SERIAL.setRxBufferSize(512);              // before begin()
  SBUS_SERIAL.setTxBufferSize(256);              // CRSF telemetry frames never wait for the FIFO
#endif
  if (rxProto > 0.5f) {
#if WOVFC_TEENSY
    SBUS_SERIAL.begin(420000, SERIAL_8N1);
#else
    SBUS_SERIAL.begin(420000, SERIAL_8N1, PIN_RCV_RX, PIN_RCV_TX);
#endif
  } else {
#if WOVFC_TEENSY
    SBUS_SERIAL.begin(100000, SBUS_INVERTED ? SERIAL_8E2_RXINV_TXINV : SERIAL_8E2);
#else
    SBUS_SERIAL.begin(100000, SERIAL_8E2, PIN_RCV_RX, PIN_RCV_TX, SBUS_INVERTED);
#endif
  }
#if !WOVFC_TEENSY
  SBUS_SERIAL.setRxTimeout(1);                   // hand over the bytes 1 symbol after a frame ends (low latency)
#endif
  sbusIdx = 0;
  crsfIdx = 0;
  lastFrameMs = 0;
  sbusFailsafe = true;
  crsfTxIdx = 0;
  logAll("I,Receiver: %s\n", rxProto > 0.5f ? (rxTelem > 0.5f ? "CRSF (420000 baud), telemetry on " RCV_TX_TXT
                                                                  : "CRSF (420000 baud), telemetry off")
                                               : "SBUS (100000 baud)");
}

static bool IRAM_ATTR rcLinkOk() {
  if (sbusFailsafe) return false;
  if (lastFrameMs == 0) return false;
  return (uint32_t)(millis() - lastFrameMs) < 250;
}

// ---- CRSF telemetry (FC -> receiver on TX5 = pin 20, since v0.31) ----
// Only with rx_proto = CRSF and rx_telem = 1. The receiver (ELRS) passes the frames down to the radio,
// where they appear as sensors (EdgeTX: "Discover new sensors"): RxBt/Curr/Capa/Bat%, Ptch/Roll/Yaw, FM.
// Frame: 0xC8 (address flight controller), length (type + payload + CRC), type, payload, CRC8 (poly 0xD5,
// over type + payload). All multi-byte values big endian.
// Schedule: one frame every 50 ms, order ATT, BAT, ATT, MODE, ATT, GPS -> attitude 10 Hz, battery, mode and GPS 3.3 Hz.
// ELRS forwards as much as its telemetry ratio allows and always sends the newest frame of each type.

static void crsfSendFrame(uint8_t type, const uint8_t* payload, uint8_t n) {
  uint8_t f[64];
  if (n > 58) return;
  f[0] = 0xC8;
  f[1] = (uint8_t)(n + 2);                        // type + payload + CRC
  f[2] = type;
  memcpy(&f[3], payload, n);
  f[3 + n] = crsfCrc8(&f[2], n + 1);
  int total = n + 4;
  if (SBUS_SERIAL.availableForWrite() < total) { crsfTxSkip++; return; }   // never block the control loop
  SBUS_SERIAL.write(f, total);
  crsfTxSent++;
}

static void crsfPut16(uint8_t* p, int32_t v) {
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  p[0] = (uint8_t)((uint16_t)v >> 8);
  p[1] = (uint8_t)((uint16_t)v & 0xFF);
}

// 0x08 battery: voltage (0.1 V), current (0.1 A, 0 without sensor), used capacity (mAh, 24 bit), remaining (%):
// with current sensor and bat_capacity from the used mAh, else estimated from the cell voltage: 3.30 V = 0 %,
// 4.20 V = 100 % (linear, rough).
static void crsfSendBattery() {
  uint8_t p[8];
  float v = batPresent() ? vbat : 0.0f;
  crsfPut16(&p[0], (int32_t)lroundf(v * 10.0f));
  crsfPut16(&p[2], curOn() && curA > 0.0f ? (int32_t)lroundf(curA * 10.0f) : 0);
  uint32_t mah = curOn() ? (uint32_t)lroundf(batMah) : 0;
  if (mah > 0xFFFFFF) mah = 0xFFFFFF;
  p[4] = (uint8_t)(mah >> 16); p[5] = (uint8_t)(mah >> 8); p[6] = (uint8_t)mah;
  int pct = 0;
  if (batRemPct() >= 0.0f) pct = (int)lroundf(batRemPct());
  else if (batPresent() && batCellCount() > 0) {
    pct = (int)lroundf((batCellV() - 3.30f) / (4.20f - 3.30f) * 100.0f);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
  }
  p[7] = (uint8_t)pct;
  crsfSendFrame(0x08, p, 8);
}

// 0x1E attitude: pitch, roll, yaw in rad * 10000. Attitude of the control frame (in forward flight that is
// the airplane attitude). Signs as on the radio displays: pitch positive = nose up, roll positive = right
// side down, yaw = heading clockwise. Our pitch_deg is positive nose down and yaw_deg counter-clockwise.
static void crsfSendAttitude() {
  uint8_t p[6];
  const float k = DEG2RAD * 10000.0f;
  float hdg = -yaw_deg;
  while (hdg > 180.0f) hdg -= 360.0f;
  while (hdg < -180.0f) hdg += 360.0f;
  crsfPut16(&p[0], (int32_t)lroundf(-pitch_deg * k));
  crsfPut16(&p[2], (int32_t)lroundf(roll_deg * k));
  crsfPut16(&p[4], (int32_t)lroundf(hdg * k));
  crsfSendFrame(0x1E, p, 6);
}

// 0x21 flight mode: zero-terminated text, short for small radio displays: "ANGLE" / "RATE".
// A trailing "*" means disarmed (same convention as Betaflight, EdgeTX shows it as is).
static void crsfSendMode() {
  char t[8];
  snprintf(t, sizeof(t), "%s%s", angleMode ? "ANGLE" : "RATE", armed ? "" : "*");
  crsfSendFrame(0x21, (const uint8_t*)t, (uint8_t)(strlen(t) + 1));
}

// 0x02 GPS: latitude, longitude (deg * 1e7), ground speed (km/h * 10), course (deg * 100), altitude (m + 1000), satellites
static void crsfSendGps() {
  uint8_t p[15];
  int32_t la = gps.lat, lo = gps.lon;
  p[0] = (uint8_t)(la >> 24); p[1] = (uint8_t)(la >> 16); p[2] = (uint8_t)(la >> 8); p[3] = (uint8_t)la;
  p[4] = (uint8_t)(lo >> 24); p[5] = (uint8_t)(lo >> 16); p[6] = (uint8_t)(lo >> 8); p[7] = (uint8_t)lo;
  uint16_t sp = (uint16_t)lroundf(gps.spd * 36.0f);
  uint16_t cr = (uint16_t)lroundf(fmodf(gps.crs + 360.0f, 360.0f) * 100.0f);
  int32_t alt = lroundf(gps.altM) + 1000;
  if (alt < 0) alt = 0;
  if (alt > 65535) alt = 65535;
  p[8] = (uint8_t)(sp >> 8); p[9] = (uint8_t)sp;
  p[10] = (uint8_t)(cr >> 8); p[11] = (uint8_t)cr;
  p[12] = (uint8_t)(alt >> 8); p[13] = (uint8_t)alt;
  p[14] = gps.sats;
  crsfSendFrame(0x02, p, 15);
}

static void IRAM_ATTR crsfTelemetryUpdate() {
  if (rxProto < 0.5f || rxTelem < 0.5f) return;
  if (!rcLinkOk()) return;                        // receiver not talking yet: nothing to send to
  uint32_t ms = millis();
  if ((uint32_t)(ms - crsfTxMs) < 50) return;
  crsfTxMs = ms;
  // order ATT, BAT, ATT, MODE, ATT, GPS (GPS only with a fix, otherwise attitude again)
  uint8_t k = crsfTxIdx++ % 6;
  if (k == 1) crsfSendBattery();
  else if (k == 3) crsfSendMode();
  else if (k == 5 && gps.fix >= 2) crsfSendGps();
  else crsfSendAttitude();
}

// stick value -1..+1 with deadband
static float IRAM_ATTR stickNorm(uint16_t us, bool reversed) {
  float s = ((float)us - 1500.0f) / 500.0f;
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  if (fabsf(s) < rcDeadband) {
    s = 0.0f;
  } else {
    s = (s - (s > 0 ? rcDeadband : -rcDeadband)) / (1.0f - rcDeadband);
  }
  return reversed ? -s : s;
}

static float IRAM_ATTR expoCurve(float s) {
  return (1.0f - rcExpo) * s + rcExpo * s * s * s;
}

// =====================================================================
// 8. MOTOR OUTPUT
// =====================================================================

#if WOVFC_TEENSY
const int ANALOG_BITS = 16;                    // input range of analogWrite: 0..65535 (fine resolution even at 50 Hz)
const float ANALOG_MAX = 65535.0f;
#else
// ESP32-S3 (since v0.40):
//   PWM / OneShot125: LEDC hardware PWM, 14 bit, one channel per motor, free running (as on the Teensy).
//   DShot600 / 300:   software on the same pins, all motors at once: one register write per edge, timed with the
//                     CPU cycle counter, interrupts of core 1 off for one frame (27 us at DShot600, 53 us at DShot300).
//   Servos S1..S4:    MCPWM group 1, one timer at sv_hz, 0.5 us steps.
const int   LEDC_BITS = 14;
const float LEDC_MAX  = 16383.0f;
#endif

static const FwMixerDef& activeFwMixer();       // section 9 (needed by motorsInit for M5)
static const int MOTOR_PINS[NMOT] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4, PIN_M5};
static int IRAM_ATTR nMotOut() { return m5Used ? 5 : 4; }  // motor outputs that are driven

static bool IRAM_ATTR escIsDshot() { return escProto > 1.5f; }
// DShot bit rate: 600 or 300 kbit/s. DShot300 is more robust (older BLHeli_S ESCs with EFM8BB1 at 24 MHz decode
// DShot600 unreliably; long signal wires). No DShot150: its frame (107 us with interrupts off) would be longer
// than the 4-byte UART receive FIFOs can bridge at 420 kBaud (CRSF).
static uint32_t dshotKbit() { return escProto > 2.5f ? 300 : 600; }
static const char* escName() {
  static const char* const N[4] = {"PWM (400 Hz, 1000..2000 us)", "OneShot125 (2 kHz, 125..250 us)", "DShot600", "DShot300"};
  int i = (int)(escProto + 0.5f); return N[i < 0 ? 0 : (i > 3 ? 3 : i)];
}

#if WOVFC_TEENSY
// ---- PWM / OneShot125 (hardware PWM via analogWrite) ----
static void writeMotor(int pin, float cmd) {
  if (cmd < 0.0f) cmd = 0.0f;
  if (cmd > 1.0f) cmd = 1.0f;
  float us = escMinUs + cmd * (escMaxUs - escMinUs);
  float duty = us * 1e-6f * escFreqHz;         // fraction of the period
  analogWrite(pin, (int)(duty * ANALOG_MAX + 0.5f));
}
#else
// ---- PWM / OneShot125 (LEDC hardware PWM) ----
static bool motLedc[NMOT] = {false, false, false, false, false};   // pin attached to the LEDC

static void motorPinRelease(int m) {             // pin back from the LEDC to a plain output, low
  if (motLedc[m]) { ledcDetach(MOTOR_PINS[m]); motLedc[m] = false; }
  pinMode(MOTOR_PINS[m], OUTPUT);
  digitalWrite(MOTOR_PINS[m], LOW);
}

static void IRAM_ATTR writeMotor(int m, float cmd) {
  if (!motLedc[m]) return;
  if (cmd < 0.0f) cmd = 0.0f;
  if (cmd > 1.0f) cmd = 1.0f;
  float us = escMinUs + cmd * (escMaxUs - escMinUs);
  float duty = us * 1e-6f * escFreqHz;         // fraction of the period
  uint32_t d = (uint32_t)(duty * LEDC_MAX + 0.5f);
  static uint32_t last[NMOT] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
  if (d == last[m]) return;                      // unchanged: skip the driver call (code from the flash, slow)
  last[m] = d;
  ledcWrite(MOTOR_PINS[m], d);
}
#endif

#if WOVFC_TEENSY
// ---- DShot600 / 300 / 150 (software, timed exactly via the CPU cycle counter) ----
#else
// ---- DShot600 / 300 (software, timed exactly via the CPU cycle counter) ----
#endif
// One frame = 16 bits: 11 bits throttle (0 = stop, 48..2047 = throttle), 1 bit telemetry request, 4 bits CRC.
// Bit time 1.667 us; "1" = 1.25 us high, "0" = 0.625 us high. All motors (4, with M5 5) are sent simultaneously,
#if WOVFC_TEENSY
// one frame takes approx. 27 us at DShot600, 53 us at DShot300 (interrupts disabled for that time; the UART FIFOs
// buffer meanwhile).
static volatile uint32_t* dsSetReg[NMOT];
static volatile uint32_t* dsClrReg[NMOT];
#else
// one frame takes approx. 27 us at DShot600, 53 us at DShot300 (interrupts of core 1 disabled for that time; the
// UART FIFOs and the SPI DMA continue meanwhile).
#endif
static uint32_t dsMask[NMOT];
#if !WOVFC_TEENSY
static uint32_t dsBitCyc = 400, dsT0h = 150, dsT1h = 300;   // CPU cycles (set in motorsInit)
static portMUX_TYPE dsMux = portMUX_INITIALIZER_UNLOCKED;
#endif

static uint16_t dshotFrame(uint16_t value) {     // value: 0 or 48..2047
  uint16_t v = (uint16_t)(value << 1);           // telemetry bit = 0
  uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
  return (uint16_t)((v << 4) | crc);
}

static uint16_t IRAM_ATTR dshotValue(float cmd) {
  if (!(cmd > 0.0f)) return 0;                   // 0 (and NaN) = motor off
  if (cmd > 1.0f) cmd = 1.0f;
  return (uint16_t)(48.0f + cmd * 1999.0f + 0.5f);
}

#if WOVFC_TEENSY
static void dshotSend(const uint16_t value[NMOT]) {
  const int n = nMotOut();
  uint16_t frame[NMOT];
  for (int m = 0; m < n; m++) frame[m] = dshotFrame(value[m]);

  const uint32_t bitCyc = F_CPU_ACTUAL / (dshotKbit() * 1000UL);   // 1000 cycles at 600 MHz for DShot600
  const uint32_t t0h = (bitCyc * 3) / 8;          // 0.625 us
  const uint32_t t1h = (bitCyc * 3) / 4;          // 1.25 us

  noInterrupts();
  uint32_t tb = ARM_DWT_CYCCNT + 50;
  for (int b = 15; b >= 0; b--) {
    while ((int32_t)(ARM_DWT_CYCCNT - tb) < 0) {}
    for (int m = 0; m < n; m++) *dsSetReg[m] = dsMask[m];                 // all high
    while ((ARM_DWT_CYCCNT - tb) < t0h) {}
    for (int m = 0; m < n; m++) if (!(frame[m] & (1u << b))) *dsClrReg[m] = dsMask[m];   // "0" bits low
    while ((ARM_DWT_CYCCNT - tb) < t1h) {}
    for (int m = 0; m < n; m++) *dsClrReg[m] = dsMask[m];                 // all low
    tb += bitCyc;
  }
  interrupts();
}
#else
// The time-critical part runs from IRAM (no flash cache miss can stretch a bit) and only touches registers and the stack.
static void IRAM_ATTR dshotWave(const uint32_t zero[16], uint32_t all, uint32_t bitCyc, uint32_t t0h, uint32_t t1h) {
  portENTER_CRITICAL(&dsMux);
  uint32_t tb = esp_cpu_get_cycle_count() + 50;
  for (int b = 15; b >= 0; b--) {
    while ((int32_t)(esp_cpu_get_cycle_count() - tb) < 0) {}
    REG_WRITE(GPIO_OUT_W1TS_REG, all);                      // all high
    while ((esp_cpu_get_cycle_count() - tb) < t0h) {}
    REG_WRITE(GPIO_OUT_W1TC_REG, zero[b]);                  // "0" bits low
    while ((esp_cpu_get_cycle_count() - tb) < t1h) {}
    REG_WRITE(GPIO_OUT_W1TC_REG, all);                      // all low
    tb += bitCyc;
  }
  portEXIT_CRITICAL(&dsMux);
}

static void IRAM_ATTR dshotSend(const uint16_t value[NMOT]) {
  const int n = nMotOut();
  uint16_t frame[NMOT];
  uint32_t all = 0, zero[16];
  for (int m = 0; m < n; m++) { frame[m] = dshotFrame(value[m]); all |= dsMask[m]; }
  for (int b = 0; b < 16; b++) {                // per bit: the pins whose bit is "0" (they go low early)
    uint32_t z = 0;
    for (int m = 0; m < n; m++) if (!(frame[m] & (1u << b))) z |= dsMask[m];
    zero[b] = z;
  }
  if (all) dshotWave(zero, all, dsBitCyc, dsT0h, dsT1h);
}
#endif

static void dshotSendZero() {
  const uint16_t z[NMOT] = {0, 0, 0, 0, 0};
  dshotSend(z);
}

// Call during blocking routines (IMU calibration, level) so DShot ESCs are not left without a signal.
// Only useful when disarmed (calib/level only work disarmed).
static void motorsKeepAlive() {
  if (escIsDshot()) dshotSendZero();
}

// Sets the protocol according to esc_proto and outputs zero throttle immediately.
// Called at startup and on every change of esc_proto.
static void motorsInit() {
#if WOVFC_TEENSY
  analogWriteResolution(ANALOG_BITS);           // also applies to the servos
  // M5 (pin 23) only when the active forward flight table uses it; otherwise the pin stays an input (A9)
#else
  static_assert(PIN_M1 < 32 && PIN_M2 < 32 && PIN_M3 < 32 && PIN_M4 < 32 && PIN_M5 < 32, "DShot: motor pins must be GPIO0..31");
  // M5 only when the active forward flight table uses it; otherwise the pin stays an input
#endif
  m5Used = false;
  if (vtolEn > 0.5f) {
    const FwMixerDef& f = activeFwMixer();
    for (int k = 0; k < f.count; k++) if (f.rows[k].out == OUT_M5) m5Used = true;
  }
#if WOVFC_TEENSY
  if (!m5Used) { motorCmd[4] = 0.0f; pinMode(PIN_M5, INPUT); }
#else
  if (!m5Used) {
    motorCmd[4] = 0.0f;
    if (motLedc[4]) { ledcDetach(PIN_M5); motLedc[4] = false; }
    pinMode(PIN_M5, INPUT);
  }
#endif
  const int n = nMotOut();
  if (escIsDshot()) {
#if !WOVFC_TEENSY
    const uint32_t cpuHz = (uint32_t)getCpuFrequencyMhz() * 1000000UL;
    dsBitCyc = cpuHz / (dshotKbit() * 1000UL);   // 400 cycles at 240 MHz for DShot600
    dsT0h = (dsBitCyc * 3) / 8;                  // 0.625 us
    dsT1h = (dsBitCyc * 3) / 4;                  // 1.25 us
#endif
    for (int m = 0; m < n; m++) {
#if WOVFC_TEENSY
      pinMode(MOTOR_PINS[m], OUTPUT);           // pin back from PWM to normal output
      digitalWriteFast(MOTOR_PINS[m], LOW);
      dsSetReg[m] = portSetRegister(MOTOR_PINS[m]);
      dsClrReg[m] = portClearRegister(MOTOR_PINS[m]);
      dsMask[m]   = digitalPinToBitMask(MOTOR_PINS[m]);
#else
      motorPinRelease(m);                        // pin back from PWM to normal output, low
      dsMask[m] = 1UL << MOTOR_PINS[m];
#endif
    }
    dshotSendZero();
    return;
  }
  if (escProto > 0.5f) {                       // OneShot125
    escFreqHz = 2000.0f;
    escMinUs  = 125.0f;
    escMaxUs  = 250.0f;
  } else {                                     // standard PWM
    escFreqHz = 400.0f;
    escMinUs  = 1000.0f;
    escMaxUs  = 2000.0f;
  }
  for (int m = 0; m < n; m++) {
#if WOVFC_TEENSY
    pinMode(MOTOR_PINS[m], OUTPUT);
    analogWriteFrequency(MOTOR_PINS[m], escFreqHz);
    writeMotor(MOTOR_PINS[m], escCalHigh ? 1.0f : 0.0f);    // maximum only during the ESC calibration
#else
    if (motLedc[m]) { ledcDetach(MOTOR_PINS[m]); motLedc[m] = false; }   // new frequency: attach again
    motLedc[m] = ledcAttach(MOTOR_PINS[m], (uint32_t)escFreqHz, LEDC_BITS);
    if (!motLedc[m]) logAll("I,ERROR: no PWM channel for M%d (GPIO%d)\n", m + 1, MOTOR_PINS[m]);
    writeMotor(m, escCalHigh ? 1.0f : 0.0f);    // maximum only during the ESC calibration
#endif
  }
}

static void IRAM_ATTR motorsOutput() {
  if (escIsDshot()) {
    uint16_t v[NMOT] = {0, 0, 0, 0, 0};
    for (int m = 0; m < nMotOut(); m++) v[m] = dshotValue(motorCmd[m]);
    dshotSend(v);
    return;
  }
#if WOVFC_TEENSY
  for (int m = 0; m < nMotOut(); m++) writeMotor(MOTOR_PINS[m], motorCmd[m]);
#else
  for (int m = 0; m < nMotOut(); m++) writeMotor(m, motorCmd[m]);
#endif
}

// ---- Servos / flaps ----
static const int SERVO_PINS[4] = {PIN_S1, PIN_S2, PIN_S3, PIN_S4};

// Setpoint -1..+1 -> pulse width in microseconds (centre +- travel, optionally reversed, limited to 500..2500 us)
static float IRAM_ATTR servoPulseUs(int i, float cmd) {
  if (!(cmd > -1.0f)) cmd = -1.0f;                 // also catches NaN
  if (cmd > 1.0f) cmd = 1.0f;
  if (svRev[i] > 0.5f) cmd = -cmd;
  float us = svCenter[i] + cmd * svThrow[i];
  if (us < 500.0f) us = 500.0f;
  if (us > 2500.0f) us = 2500.0f;
  return us;
}

#if WOVFC_TEENSY
static void writeServo(int i, float cmd) {
  float us = servoPulseUs(i, cmd);
  float duty = us * 1e-6f * svHz;
  analogWrite(SERVO_PINS[i], (int)(duty * ANALOG_MAX + 0.5f));
}
#else
// MCPWM group 1: one timer (period = 1 / sv_hz), two operators with two comparators/generators each.
// Pulse starts at timer zero, ends at the comparator. New pulse widths take effect at the next period.
const uint32_t SV_RES_HZ = 2000000;                // 0.5 us per tick
static mcpwm_timer_handle_t svTimer = nullptr;
static mcpwm_oper_handle_t  svOper[2] = {nullptr, nullptr};
static mcpwm_cmpr_handle_t  svCmp[4] = {nullptr, nullptr, nullptr, nullptr};
static mcpwm_gen_handle_t   svGen[4] = {nullptr, nullptr, nullptr, nullptr};
static uint32_t svPeriodTicks = 40000;

static void servosHwFree() {
  if (svTimer) {
    mcpwm_timer_start_stop(svTimer, MCPWM_TIMER_STOP_EMPTY);
    mcpwm_timer_disable(svTimer);
  }
  for (int i = 0; i < 4; i++) {
    if (svGen[i]) { mcpwm_del_generator(svGen[i]); svGen[i] = nullptr; }
    if (svCmp[i]) { mcpwm_del_comparator(svCmp[i]); svCmp[i] = nullptr; }
  }
  for (int o = 0; o < 2; o++) if (svOper[o]) { mcpwm_del_operator(svOper[o]); svOper[o] = nullptr; }
  if (svTimer) { mcpwm_del_timer(svTimer); svTimer = nullptr; }
}

static bool servosHwInit(float hz) {
  servosHwFree();
  uint32_t per = (uint32_t)((float)SV_RES_HZ / hz + 0.5f);
  if (per > 65000) per = 65000;                    // 16-bit counter (40 Hz = 50000 ticks)
  svPeriodTicks = per;
  mcpwm_timer_config_t tc;
  memset(&tc, 0, sizeof(tc));
  tc.group_id = 1;
  tc.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  tc.resolution_hz = SV_RES_HZ;
  tc.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  tc.period_ticks = per;
  if (mcpwm_new_timer(&tc, &svTimer) != ESP_OK) { svTimer = nullptr; return false; }
  bool ok = true;
  for (int o = 0; o < 2 && ok; o++) {
    mcpwm_operator_config_t oc;
    memset(&oc, 0, sizeof(oc));
    oc.group_id = 1;
    ok = mcpwm_new_operator(&oc, &svOper[o]) == ESP_OK && mcpwm_operator_connect_timer(svOper[o], svTimer) == ESP_OK;
  }
  for (int i = 0; i < 4 && ok; i++) {
    mcpwm_oper_handle_t op = svOper[i / 2];
    mcpwm_comparator_config_t cc;
    memset(&cc, 0, sizeof(cc));
    cc.flags.update_cmp_on_tez = true;             // new value at the start of the next period (no cut pulses)
    mcpwm_generator_config_t gc;
    memset(&gc, 0, sizeof(gc));
    gc.gen_gpio_num = SERVO_PINS[i];
    ok = mcpwm_new_comparator(op, &cc, &svCmp[i]) == ESP_OK && mcpwm_new_generator(op, &gc, &svGen[i]) == ESP_OK;
    if (!ok) break;
    mcpwm_comparator_set_compare_value(svCmp[i], 1500 * (SV_RES_HZ / 1000000UL));
    mcpwm_generator_set_action_on_timer_event(svGen[i],
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(svGen[i],
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, svCmp[i], MCPWM_GEN_ACTION_LOW));
  }
  if (ok) ok = mcpwm_timer_enable(svTimer) == ESP_OK && mcpwm_timer_start_stop(svTimer, MCPWM_TIMER_START_NO_STOP) == ESP_OK;
  if (!ok) { servosHwFree(); return false; }
  return true;
}

static void IRAM_ATTR writeServo(int i, float cmd) {
  if (!svCmp[i]) return;
  float us = servoPulseUs(i, cmd);
  uint32_t t = (uint32_t)(us * (SV_RES_HZ / 1000000UL) + 0.5f);
  if (t >= svPeriodTicks) t = svPeriodTicks - 1;   // pulse longer than the period (e.g. 2500 us at 400 Hz)
  static uint32_t last[4] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
  static mcpwm_cmpr_handle_t lastCmp[4] = {nullptr, nullptr, nullptr, nullptr};
  if (t == last[i] && svCmp[i] == lastCmp[i]) return;   // unchanged: skip the driver call (code from the flash)
  last[i] = t; lastCmp[i] = svCmp[i];
  mcpwm_comparator_set_compare_value(svCmp[i], t);
}
#endif

static void servosInit() {                         // sets the frequency (parameter sv_hz) and moves all servos to centre
#if WOVFC_TEENSY
  for (int i = 0; i < 4; i++) analogWriteFrequency(SERVO_PINS[i], svHz);
#else
  if (!servosHwInit(svHz)) logAll("I,ERROR: servo outputs (MCPWM) not available\n");
#endif
  for (int i = 0; i < 4; i++) writeServo(i, 0.0f);
}

// Servos always follow the mixer, armed or not (since v0.33); the servo test has priority
static void IRAM_ATTR servosOutput() {
  for (int i = 0; i < 4; i++) {
    float v = 0.0f;
    if (stestServo == i + 1 && (int32_t)(millis() - stestUntil) < 0) v = stestLevel;
    else v = servoCmd[i];
    writeServo(i, v);
  }
}

// =====================================================================
// 9. ARMING
// =====================================================================

static void resetPid() {
  for (int i = 0; i < 3; i++) integ[i] = 0;
}

static float transitionInput();   // Section 10: transition input 0..1 from the receiver

static void IRAM_ATTR updateArming(bool link) {
  const bool armSw = rc[CH_ARM] > ARM_SWITCH_US;
  const bool tiltOk = fabsf(roll_deg) < armMaxTilt && fabsf(pitch_deg) < armMaxTilt;
  static bool armSwPrev = false;

  if (link && !armSw) armSwitchSeenLow = true;

  if (armed) {
    if (!armSw) {
      armed = false;
      logAll("I,DISARMED: switch\n");
    } else if (!link) {
      armed = false;
      armSwitchSeenLow = false;
      logAll("I,DISARMED: radio link lost\n");
    } else if (imuError) {
      armed = false;
      armSwitchSeenLow = false;
      logAll("I,DISARMED: IMU error\n");
    }
    if (!armed) resetPid();
  } else {
    const char* reason = nullptr;
    if (escCalState != 0) reason = "ESC calibration running";
    else if (!link) reason = "no radio signal";
    else if (!armSwitchSeenLow) reason = "switch the arm switch off first, then on";
    else if (!calibOK) reason = "IMU not calibrated";
    else if (imuError) reason = "IMU error";
    else if (!tiltOk) reason = "vehicle not level (or IMU angles wrong)";
    else if (rc[CH_THR] >= THR_ARM_MAX_US) reason = "throttle not low";
    else if (vtolEn > 0.5f && hoverEn > 0.5f && transitionInput() > 0.05f) reason = "transition switch not in hover";

    armBlocked = (reason != nullptr && link);
    static uint32_t lastWarnMs = 0;
    if (armSw && reason == nullptr) {
      armed = true;
      osdDemo = false;                       // end OSD demo (simulated values must never show in flight)
      osdStatsT0 = 0;                        // and the statistics page
      if (!planeMode) { trPos = 0.0f; trAngle = 0.0f; trRate = 0.0f; }   // start always in hover (bench fader)
      mtestMotor = 0;                        // end motor test
      stestServo = 0;                        // end servo test
      resetPid();
      logAll("I,ARMED\n");
    } else if (armSw && (!armSwPrev || (uint32_t)(millis() - lastWarnMs) > 2000)) {
      lastWarnMs = millis();
      logAll("I,ARM refused: %s\n", reason);
    }
  }
  armSwPrev = armSw;
}

// =====================================================================
// 10. CONTROLLER, TRANSITION AND MIXER
// =====================================================================

// Transition input 0 (hover) .. 1 (forward flight) from the receiver channel transition_ch.
// 1000 us = 0, 1500 us = transition_mid, 2000 us = 1, linear in between. Small zones at the ends and at
// the centre make sure a switch really reaches 0, transition_mid and 1.
static float IRAM_ATTR transitionInput() {
  int ch = (int)(transitionCh + 0.5f) - 1;
  if (ch < 0 || ch > 15) return 0.0f;
  float u = ((float)rc[ch] - 1500.0f) / 500.0f;
  float a = fabsf(u);
  a = (a - 0.04f) / 0.92f;                     // 0..4 % -> 0, 96..100 % -> 1
  if (a < 0.0f) a = 0.0f;
  if (a > 1.0f) a = 1.0f;
  float m = transitionMid;
  return (u < 0.0f) ? m * (1.0f - a) : m + (1.0f - m) * a;
}

// Fader: trPos follows the input with limited speed (one full transition = transition_time seconds).
// Called once per control loop, before updateEuler() and computeSetpoints().
static void IRAM_ATTR updateTransition(float dt) {
  vtolOn = vtolEn > 0.5f;
  planeMode = vtolOn && hoverEn < 0.5f;
  if (planeMode) {                             // airplane: always forward flight, also disarmed (servos for setup)
    trCmd = 1.0f;
    trPos = 1.0f;
    trAngle = 0.0f;
    trRate = 0.0f;
    return;
  }
  if (!vtolOn) {                               // no forward flight: always hover
    trCmd = 0.0f;
    trPos = 0.0f;
    trAngle = 0.0f;
    trRate = 0.0f;
    return;
  }
  // Disarmed the fader follows the switch as well (bench test: servos and live horizon in the forward flight
  // frame). Arming needs the switch in hover and sets the fader to hover (see updateArming).
  trCmd = transitionInput();
  float target = trCmd;
  // Throttle low keeps the fader in hover only while it is in hover (start from the ground). Once it has left
  // hover, throttle has no influence: cutting throttle in forward flight (gliding) never switches back to hover.
  if (armed && lowThrottle && trPos <= 0.0f) target = 0.0f;
  float step = dt / (transitionTime < 0.1f ? 0.1f : transitionTime);
  float prev = trPos;
  if (target > trPos) { trPos += step; if (trPos > target) trPos = target; }
  else if (target < trPos) { trPos -= step; if (trPos < target) trPos = target; }
  trAngle = trPos * trAngleMax();
  trRate = (trPos - prev) / dt * trAngleMax();
}

float spCtrl[3] = {0, 0, 0};                    // rate setpoints in the control frame (for the log)
float rateSpFw[3] = {0, 0, 0};                  // rate setpoints of the forward flight controller (airplane frame)

static void IRAM_ATTR computeSetpoints() {
  float rs = expoCurve(stickNorm(rc[CH_ROLL],  revRoll  > 0.5f));
  float ps = expoCurve(stickNorm(rc[CH_PITCH], revPitch > 0.5f));
  float ys = expoCurve(stickNorm(rc[CH_YAW],   revYaw   > 0.5f));
  angleMode = rcModeUs() < 1500;
  // fw_force_rate: full forward flight always in RATE mode (hover and partial positions follow the switch)
  if (fwForceRate > 0.5f && vtolOn && trPos >= 0.98f) angleMode = false;
  // share of forward flight for rates and trims (airplane: trPos = 1)
  const float kFw = vtolOn ? trPos : 0.0f;
  const float hvTrimK = 1.0f - kFw;             // hover attitude trim fades out with the fader
  angSp[0] = rs * angleMax + trimHvRoll * hvTrimK;
  angSp[1] = ps * angleMax + trimHvPitch * hvTrimK;

  // 1) setpoints in the control frame (roll_deg/pitch_deg are control frame angles)
  float sp[3];
  if (angleMode) {
    float r = angleP * (angSp[0] - roll_deg);
    float p = angleP * (angSp[1] - pitch_deg);
    if (r > angleMaxRate) r = angleMaxRate;
    if (r < -angleMaxRate) r = -angleMaxRate;
    if (p > angleMaxRate) p = angleMaxRate;
    if (p < -angleMaxRate) p = -angleMaxRate;
    sp[0] = r;
    sp[1] = p;
  } else {
    // stick rates: hover rates blended into the forward flight rates with the fader (since v0.35)
    sp[0] = rs * (rateRP + (fwRateR - rateRP) * kFw);
    sp[1] = ps * (rateRP + (fwRateP - rateRP) * kFw);
  }
  sp[1] += trRate;                            // transition: the vehicle pitches along with the fader
  sp[2] = -ys * (rateYaw + (fwRateY - rateYaw) * kFw);   // stick right = clockwise = negative yaw
  for (int a = 0; a < 3; a++) spCtrl[a] = sp[a];

  // 2) rotate into the vehicle frame (rate PIDs and mixer work there): roll and yaw are blended and swapped.
  //    Control frame X = cos(a) * X_v + sin(a) * Z_v, Z = -sin(a) * X_v + cos(a) * Z_v, Y unchanged.
  if (trAngle != 0.0f) {
    float c = cosf(trAngle * DEG2RAD), s = sinf(trAngle * DEG2RAD);
    rateSp[0] = c * sp[0] - s * sp[2];
    rateSp[1] = sp[1];
    rateSp[2] = s * sp[0] + c * sp[2];
  } else {
    rateSp[0] = sp[0];
    rateSp[1] = sp[1];
    rateSp[2] = sp[2];
  }
  // 3) forward flight controller: into the airplane frame (= vehicle frame pitched by transition_angle), i.e. a
  //    rotation by (transition_angle - trAngle). At the end of the transition it is exactly the pilot setpoint.
  if (vtolOn) {
    float phi = (trAngleMax() - trAngle) * DEG2RAD;
    float c = cosf(phi), s = sinf(phi);
    rateSpFw[0] = c * sp[0] + s * sp[2];
    rateSpFw[1] = sp[1];
    rateSpFw[2] = -s * sp[0] + c * sp[2];
  } else {
    rateSpFw[0] = rateSpFw[1] = rateSpFw[2] = 0.0f;
  }

  float t = ((float)rc[CH_THR] - THR_STICK_LOW_US) / (2000.0f - THR_STICK_LOW_US);
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  thrNorm = t;
  lowThrottle = ((float)rc[CH_THR] < THR_STICK_LOW_US + 10.0f);
}

bool pidLimited[3] = {false, false, false};     // PID output was at the limit in this pass

static void IRAM_ATTR runRatePid(float dt, bool active) {
  for (int a = 0; a < 3; a++) {
    float err = rateSp[a] - gyroB[a];
    // D term on measurement (no kick on stick step), followed by its own D filter chain
    float dRaw = -(gyroB[a] - dPrev[a]) / dt;
    dPrev[a] = gyroB[a];
    float d = notchApply(dtermNotch[a], dRaw);
    d = lpfApply(dtermLpf1[a], d);
    d = lpfApply(dtermLpf2[a], d);
    dF[a] = d;
    if (active && !(airActive && lowThrottle)) {
      integ[a] += Ki[a] * err * dt;
      if (integ[a] > limI) integ[a] = limI;
      if (integ[a] < -limI) integ[a] = -limI;
    } else if (!active) {
      integ[a] = 0;
    }                                            // Air Mode at zero throttle: I term held (no wind-up on the ground)
    float lim = (a < 2) ? limOutRP : limOutYaw;
    float pTerm = Kp[a] * err;
    if (a == 2 && yawPLpfOn) pTerm = pt1Apply(yawPLpf, pTerm);   // smooth yaw P
    float out = pTerm + integ[a] + Kd[a] * d + Kff[a] * rateSp[a];   // feedforward directly from the setpoint rate
    pidP[a] = pTerm;
    pidD[a] = Kd[a] * d;
    pidF[a] = Kff[a] * rateSp[a];
    pidLimited[a] = (out > lim || out < -lim);
    if (out > lim) out = lim;
    if (out < -lim) out = -lim;
    pidOut[a] = out;
  }
}

// Forward flight rate PID: same structure as runRatePid, but in the airplane frame with the fw_* gains.
float gyroFw[3] = {0, 0, 0};                     // gyro in the airplane frame (deg/s)
float integFw[3] = {0, 0, 0}, dPrevFw[3] = {0, 0, 0};
float pidOutFw[3] = {0, 0, 0};
float pidPFw[3] = {0, 0, 0}, pidDFw[3] = {0, 0, 0}, pidFFw[3] = {0, 0, 0};

static void IRAM_ATTR runFwPid(float dt, bool active) {
  float c = cosf(trAngleMax() * DEG2RAD), s = sinf(trAngleMax() * DEG2RAD);
  gyroFw[0] = c * gyroB[0] + s * gyroB[2];
  gyroFw[1] = gyroB[1];
  gyroFw[2] = -s * gyroB[0] + c * gyroB[2];
  for (int a = 0; a < 3; a++) {
    float err = rateSpFw[a] - gyroFw[a];
    float dRaw = -(gyroFw[a] - dPrevFw[a]) / dt;
    dPrevFw[a] = gyroFw[a];
    float d = notchApply(fwDtNotch[a], dRaw);
    d = lpfApply(fwDtLpf1[a], d);
    d = lpfApply(fwDtLpf2[a], d);
    if (active) {
      integFw[a] += fwKi[a] * err * dt;
      if (integFw[a] > limI) integFw[a] = limI;
      if (integFw[a] < -limI) integFw[a] = -limI;
    } else {
      integFw[a] = 0;
    }
    float pTerm = fwKp[a] * err;
    if (a == 2 && yawPLpfOn) pTerm = pt1Apply(fwYawPLpf, pTerm);
    float out = pTerm + integFw[a] + fwKd[a] * d + fwKff[a] * rateSpFw[a];
    pidPFw[a] = pTerm;
    pidDFw[a] = fwKd[a] * d;
    pidFFw[a] = fwKff[a] * rateSpFw[a];
    if (out > fwLimOut) out = fwLimOut;
    if (out < -fwLimOut) out = -fwLimOut;
    pidOutFw[a] = out;
  }
}

// X mixer. Positive roll/pitch/yaw output follows the conventions in the file header.
static float clamp1(float v) {
  if (!(v > -1.0f)) return -1.0f;                // also catches NaN
  if (v > 1.0f) return 1.0f;
  return v;
}

static const MixerDef& activeMixer() {
  int f = (int)(frameType + 0.5f);
  if (f < 0 || f >= MIXER_COUNT) f = 0;
  return MIXERS[f];
}

static int outPin(uint8_t out) {
  static const int pins[9] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4, PIN_S1, PIN_S2, PIN_S3, PIN_S4, PIN_M5};
  return (out >= 1 && out <= 9) ? pins[out - 1] : -1;
}

static const FwMixerDef& activeFwMixer() {
  int f = (int)(fwFrameType + 0.5f);
  if (f < 0 || f >= FW_MIXER_COUNT) f = 0;
  return FW_MIXERS[f];
}

static int motorIndex(uint8_t out) {      // OUT_M1..OUT_M4 -> 0..3, OUT_M5 -> 4, servos -> -1
  if (out >= OUT_M1 && out <= OUT_M4) return out - OUT_M1;
  return out == OUT_M5 ? 4 : -1;
}

// Adds one table with weight w (blend share). mw = share with which each motor is present.
// motYawLim >= 0: limit the yaw term of each motor to +-motYawLim (forward flight thrust vectoring), < 0: no limit.
static void mixAdd(const MixRow* rows, uint8_t count, float svGain, float w, float r, float p, float y,
                   float base, float m[NMOT], float mw[NMOT], float sv[4], float motYawLim) {
  for (int k = 0; k < count; k++) {
    const MixRow& x = rows[k];
    const int i = motorIndex(x.out);
    if (i >= 0) {
      if (i == 4 && !m5Used) continue;          // M5 not set up (pin 23 not an output)
      mw[i] += w;
      float yt = x.yaw * y;
      if (motYawLim >= 0.0f) { if (yt > motYawLim) yt = motYawLim; if (yt < -motYawLim) yt = -motYawLim; }
      m[i] += w * (x.thr * base + x.roll * r + x.pitch * p + yt);
    } else if (x.out >= OUT_S1 && x.out <= OUT_S4) {
      int i = x.out - OUT_S1;
      sv[i] += w * (svGain * (x.roll * r + x.pitch * p + x.yaw * y) + x.thr * thrNorm);
    }
  }
}

// Table mixer: hover table (section 1b), with VTOL blended with the forward flight table (section 1c).
static void IRAM_ATTR mixTable(const MixerDef& d) {
  float r = pidOut[0];
  float p = pidOut[1];
  float y = pidOut[2] * (motYawSign < 0.0f ? -1.0f : 1.0f);
  float base = motIdle + thrNorm * (1.0f - motIdle);
  float fwShare = vtolOn ? trPos : 0.0f;
  float hvShare = 1.0f - fwShare;

  float m[NMOT] = {0, 0, 0, 0, 0};
  float mw[NMOT] = {0, 0, 0, 0, 0};
  float sv[4] = {0, 0, 0, 0};
  if (hvShare > 0.0f) mixAdd(d.rows, d.count, d.servoGainBi ? biElvGain : 1.0f, hvShare, r, p, y, base, m, mw, sv, -1.0f);
  if (fwShare > 0.0f) {
    const FwMixerDef& f = activeFwMixer();
    // forward flight controller output (airplane frame), direction per axis with fw_rev_*
    // + trim_fw_roll / trim_fw_pitch (% output, + = like stick right / forward), weighted with fwShare by mixAdd
    float ra = (pidOutFw[0] + trimFwRoll * 0.01f) * (fwRev[0] > 0.5f ? -1.0f : 1.0f);
    float pa = (pidOutFw[1] + trimFwPitch * 0.01f) * (fwRev[1] > 0.5f ? -1.0f : 1.0f);
    float ya = pidOutFw[2] * (fwRev[2] > 0.5f ? -1.0f : 1.0f);
    mixAdd(f.rows, f.count, f.servoGainBi ? biElvGain : 1.0f, fwShare, ra, pa, ya, base, m, mw, sv, fwYawMot);
    // Motor tilt (tilting_motors = 1): tilt servos of the hover layout and of the forward flight table go from
    // 0 % = motor vertical (hover) to +100 % = horizontal (forward flight) with the fader. The hover yaw
    // deflection of the layout (tricopter: front motors tilted in opposite directions) is already in sv[],
    // weighted with the hover share, and stays on top, so it fades out towards forward flight.
    if (tiltingMotors > 0.5f) {
      uint8_t tm = f.tiltMask | d.tiltMask;
      for (int i = 0; i < 4; i++) if (tm & (1u << i)) sv[i] += fwShare;
    }
  }
  bool used[NMOT];
  for (int i = 0; i < NMOT; i++) used[i] = mw[i] > 0.01f;   // motor present in the active blend (else: stopped)
  for (int i = 0; i < 4; i++) servoCmd[i] = clamp1(sv[i]);

  if (lowThrottle && trPos < 0.5f && !airActive) {   // on the ground: idle, no control on the motors
    for (int i = 0; i < NMOT; i++) motorCmd[i] = used[i] ? motIdle : 0.0f;
    return;
  }
  float mx = -1e9f, mn = 1e9f;
  for (int i = 0; i < NMOT; i++) if (used[i]) { if (m[i] > mx) mx = m[i]; if (m[i] < mn) mn = m[i]; }
  if (airActive && mx > mn) {
    // Air Mode: keep the differences between the motors (= control authority) at any throttle. If they do not fit
    // between mot_idle and 100 %, they are scaled down around the middle; then the whole set is moved into range.
    float range = 1.0f - motIdle;
    if (mx - mn > range) {
      float mid = 0.5f * (mx + mn), k = range / (mx - mn);
      for (int i = 0; i < NMOT; i++) if (used[i]) m[i] = mid + (m[i] - mid) * k;
      mx = mid + (mx - mid) * k;
      mn = mid + (mn - mid) * k;
    }
    if (mn < motIdle) {                          // raise all evenly (zero throttle: motors spin up for control)
      float shift = motIdle - mn;
      for (int i = 0; i < NMOT; i++) if (used[i]) m[i] += shift;
      mx += shift;
    }
  }
  if (mx > 1.0f) {
    float shift = mx - 1.0f;                     // lower all evenly, differences are preserved
    for (int i = 0; i < NMOT; i++) if (used[i]) m[i] -= shift;
  }
  for (int i = 0; i < NMOT; i++) {
    if (!used[i]) { motorCmd[i] = 0.0f; continue; }
    float v = m[i];
    if (!(v >= motIdle)) v = motIdle;            // also catches NaN
    if (v > 1.0f) v = 1.0f;
    motorCmd[i] = v;
  }
}

static void IRAM_ATTR mixMotors() {
  if (!armed) {
    // Servos stay active when disarmed (setup: direction of each servo against sticks and tilt can be checked
    // without arming). The mixer runs normally; the controller works without I term (reset while disarmed).
    // Motors stay off. Without a calibrated IMU the servos hold the centre.
    if (calibOK) mixTable(activeMixer());
    else for (int i = 0; i < 4; i++) servoCmd[i] = 0;
    for (int i = 0; i < NMOT; i++) motorCmd[i] = 0;
    // Motor test: disarmed only, keeps running only briefly unless renewed
    if (mtestMotor >= 1 && mtestMotor <= nMotOut() && (int32_t)(millis() - mtestUntil) < 0) {
      motorCmd[mtestMotor - 1] = mtestLevel;
    }
    if (escCalHigh) for (int i = 0; i < nMotOut(); i++) motorCmd[i] = 1.0f;   // ESC calibration: all outputs at maximum
    return;
  }
  mixTable(activeMixer());
}

// All mixer tables for the configurator ("mixinfo"). Sent in portions by mixPump(): one line per port per control loop,
// only with room in the send buffer. Sent in one go (about 5 KB), lines got lost or cut over USB right after connecting.
static int mixInfoLines() {
  int n = 1;                                     // + terminator OK,mixinfo
  for (int f = 0; f < MIXER_COUNT; f++) n += 1 + MIXERS[f].count;
  for (int f = 0; f < FW_MIXER_COUNT; f++) n += 1 + FW_MIXERS[f].count;
  return n;
}

static void mixInfoLine(Port& p, int idx) {      // line idx (0 ..) of the listing
  for (int f = 0; f < MIXER_COUNT; f++) {
    const MixerDef& d = MIXERS[f];
    if (idx == 0) { portf(p, "X,%d,%s,%d,%d\n", f, d.name, d.servoGainBi ? 1 : 0, d.tiltMask); return; }   // + tilt mask (since v0.33)
    if (idx <= d.count) {
      const MixRow& w = d.rows[idx - 1];
      portf(p, "XO,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%s\n", f, w.out, outPin(w.out), w.thr, w.roll, w.pitch, w.yaw, w.label);
      return;
    }
    idx -= 1 + d.count;
  }
  for (int f = 0; f < FW_MIXER_COUNT; f++) {     // forward flight tables (VTOL)
    const FwMixerDef& d = FW_MIXERS[f];
    if (idx == 0) { portf(p, "XF,%d,%s,%d,%d\n", f, d.name, d.servoGainBi ? 1 : 0, d.tiltMask); return; }
    if (idx <= d.count) {
      const MixRow& w = d.rows[idx - 1];
      portf(p, "XFO,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%s\n", f, w.out, outPin(w.out), w.thr, w.roll, w.pitch, w.yaw, w.label);
      return;
    }
    idx -= 1 + d.count;
  }
  portf(p, "OK,mixinfo,%d,%d\n", MIXER_COUNT, FW_MIXER_COUNT);   // + number of forward flight tables (configurator checks)
}

static void mixPump() {
  if (armed) return;                              // configurator off while armed (resumes after disarming)
  for (int i = 0; i < 2; i++) {
    Port& p = ports[i];
    if (p.mixPending <= 0) continue;
    if (p.io->availableForWrite() < 200) continue;
    mixInfoLine(p, mixInfoLines() - p.mixPending);
    p.mixPending--;
  }
}

// =====================================================================
// 11. PARAMETERS: DEFAULTS, EEPROM, COMMANDS
// =====================================================================

static void paramsDefaults() {
  for (int i = 0; i < PARAM_COUNT; i++) *PARAMS[i].ptr = PARAMS[i].def;
}

static void osdBegin();                  // section 12d

static void applyParamHooks(uint8_t hooks) {
  if (hooks & HK_FILTER) updateFilterCoeffs();
  if (hooks & HK_RX) rxBegin();
  if (hooks & HK_SERVO) servosInit();
  if (hooks & HK_FRAME) {
    for (int i = 0; i < 4; i++) { motorCmd[i] = 0; servoCmd[i] = 0; }
    motorCmd[4] = 0;
    resetPid();
    const MixerDef& d = activeMixer();
    logAll("I,Layout: %s (%d outputs)\n", d.name, d.count);
  }
  if (hooks & HK_MOTOR) {
    motorsInit();
    logAll("I,ESC protocol: %s\n", escName());
  }
  if (hooks & HK_VTOL) {
    trPos = 0.0f; trAngle = 0.0f; trRate = 0.0f;
    motorsInit();                                // M5 (pin 23) on or off with the forward flight table (v0.37)
    planeMode = vtolEn > 0.5f && hoverEn < 0.5f;
    if (planeMode)
      logAll("I,Airplane (forward flight only): %s\n", activeFwMixer().name);
    else if (vtolEn > 0.5f)
      logAll("I,VTOL on: forward flight %s, tilt angle %.0f deg, motors %s\n", activeFwMixer().name,
             transitionAngle, tiltingMotors > 0.5f ? "tilting" : "fixed");
    else
      logAll("I,Multicopter (hover only)\n");
  }
  if (hooks & HK_OSD) osdBegin();
  if (hooks & HK_MOUNT) {
    updateMount();
    if (calibOK) initAttitudeFromAcc();      // re-determine attitude with the new mounting orientation
  }
}

static void applyAllHooks() {
  applyParamHooks(HK_FILTER | HK_MOUNT | HK_RX | HK_SERVO | HK_MOTOR | HK_FRAME | HK_VTOL | HK_OSD);
}

// Renamed parameters: old name -> new name (old backup files and terminal commands keep working)
static const char* const PARAM_ALIAS[][2] = {
  {"angle_maxrate", "maxdeg_rp_angle"},
  {"rate_rp",       "maxdeg_rp_rate"},
  {"rate_yaw",      "maxdeg_yaw_rate"},
  {"vtol_en",       "fw_en"},
};

static const Param* findParam(const char* name) {
  for (const auto& al : PARAM_ALIAS) if (strcmp(al[0], name) == 0) { name = al[1]; break; }
  for (int i = 0; i < PARAM_COUNT; i++) {
    if (strcmp(PARAMS[i].name, name) == 0) return &PARAMS[i];
  }
  return nullptr;
}

// ---- EEPROM: [magic 4][version 2][count 2][floats ...][checksum 4] ----
const uint32_t EE_MAGIC   = 0x51464330UL;    // "QFC0"
const uint16_t EE_VERSION = 2;           // 2: new parameters are appended at the end, older data stays readable
const uint16_t EE_V1_COUNT = 32;         // version 1 (wovFC v0.3) had exactly 32 parameters

static uint32_t fnv1a(const uint8_t* d, size_t n, uint32_t h) {
  for (size_t i = 0; i < n; i++) {
    h ^= d[i];
    h *= 16777619UL;
  }
  return h;
}

static bool paramsSave() {
  uint8_t hdr[8];
  uint16_t cnt = (uint16_t)PARAM_COUNT;
  memcpy(hdr, &EE_MAGIC, 4);
  memcpy(hdr + 4, &EE_VERSION, 2);
  memcpy(hdr + 6, &cnt, 2);
  float vals[PARAM_COUNT];
  for (int i = 0; i < PARAM_COUNT; i++) vals[i] = *PARAMS[i].ptr;
  uint32_t h = fnv1a(hdr, 8, 2166136261UL);
  h = fnv1a((const uint8_t*)vals, sizeof(vals), h);
  int addr = 0;
  for (int i = 0; i < 8; i++) eeWrite(addr++, hdr[i]);
  const uint8_t* vb = (const uint8_t*)vals;
  for (size_t i = 0; i < sizeof(vals); i++) eeWrite(addr++, vb[i]);
  const uint8_t* hb = (const uint8_t*)&h;
  for (int i = 0; i < 4; i++) eeWrite(addr++, hb[i]);
  eeCommit();
  return true;
}

// Store one parameter only: the stored block is read, this one value replaced and the block written back.
// So unsaved changes of other parameters are not written. Invalid or missing block: full save.
static bool paramsSaveOne(const Param* p) {
  int idx = (int)(p - PARAMS);
  uint8_t hdr[8];
  for (int i = 0; i < 8; i++) hdr[i] = EEPROM.read(i);
  uint32_t magic; uint16_t ver, cnt;
  memcpy(&magic, hdr, 4); memcpy(&ver, hdr + 4, 2); memcpy(&cnt, hdr + 6, 2);
  if (magic != EE_MAGIC || ver != EE_VERSION || cnt < 1 || cnt > PARAM_COUNT) return paramsSave();
  float vals[PARAM_COUNT];
  for (int i = 0; i < PARAM_COUNT; i++) vals[i] = PARAMS[i].def;     // not stored yet = default
  const size_t nbytes = (size_t)cnt * sizeof(float);
  uint8_t* vb = (uint8_t*)vals;
  for (size_t i = 0; i < nbytes; i++) vb[i] = EEPROM.read((int)(8 + i));
  uint32_t stored = 0;
  uint8_t* sb = (uint8_t*)&stored;
  for (int i = 0; i < 4; i++) sb[i] = EEPROM.read((int)(8 + nbytes + i));
  uint32_t h = fnv1a(hdr, 8, 2166136261UL);
  h = fnv1a(vb, nbytes, h);
  if (h != stored) return paramsSave();
  vals[idx] = *p->ptr;
  uint16_t n = (uint16_t)PARAM_COUNT;
  memcpy(hdr + 6, &n, 2);
  h = fnv1a(hdr, 8, 2166136261UL);
  h = fnv1a((const uint8_t*)vals, sizeof(vals), h);
  int addr = 0;
  for (int i = 0; i < 8; i++) eeWrite(addr++, hdr[i]);
  for (size_t i = 0; i < sizeof(vals); i++) eeWrite(addr++, ((const uint8_t*)vals)[i]);
  for (int i = 0; i < 4; i++) eeWrite(addr++, ((const uint8_t*)&h)[i]);
  eeCommit();
  return true;
}

int eeFixed = 0;                         // parameters reset to default on the last load (value out of range)

static bool paramsLoad() {
  uint8_t hdr[8];
  for (int i = 0; i < 8; i++) hdr[i] = EEPROM.read(i);
  uint32_t magic;
  uint16_t ver, cnt;
  memcpy(&magic, hdr, 4);
  memcpy(&ver, hdr + 4, 2);
  memcpy(&cnt, hdr + 6, 2);
  if (magic != EE_MAGIC) return false;
  // Version 2: any number (up to PARAM_COUNT) of parameters; version 1: only the exact layout of v0.3
  bool ok = (ver == EE_VERSION && cnt >= 1 && cnt <= PARAM_COUNT) || (ver == 1 && cnt == EE_V1_COUNT);
  if (!ok) return false;
  float vals[PARAM_COUNT];
  for (int i = 0; i < PARAM_COUNT; i++) vals[i] = PARAMS[i].def;     // not stored = default
  const size_t nbytes = (size_t)cnt * sizeof(float);
  uint8_t* vb = (uint8_t*)vals;
  for (size_t i = 0; i < nbytes; i++) vb[i] = EEPROM.read((int)(8 + i));
  uint32_t stored = 0;
  uint8_t* sb = (uint8_t*)&stored;
  for (int i = 0; i < 4; i++) sb[i] = EEPROM.read((int)(8 + nbytes + i));
  uint32_t h = fnv1a(hdr, 8, 2166136261UL);
  h = fnv1a(vb, nbytes, h);
  if (h != stored) return false;
  eeFixed = 0;
  for (int i = 0; i < (int)cnt; i++) {
    if (!(vals[i] >= PARAMS[i].mn && vals[i] <= PARAMS[i].mx)) { vals[i] = PARAMS[i].def; eeFixed++; }   // also catches NaN
  }
  for (int i = 0; i < PARAM_COUNT; i++) *PARAMS[i].ptr = vals[i];
  return true;
}

// ---- Vehicle name: own EEPROM block [ 'N' ][ 'M' ][length][24 bytes text][checksum] at address 1040 ----
#if WOVFC_TEENSY
const int EE_NAME_ADDR = 1040;           // Teensy 4.0: 1080 bytes EEPROM, parameter block ends far below
#else
// ESP32 (since v0.40): the EEPROM is emulated in flash (EEPROM.begin(EE_SIZE) in setup, EEPROM.commit() after
// writing). Same layout and addresses as on the Teensy 4.0 (1080 bytes).
const int EE_SIZE = 1536;
const int EE_NAME_ADDR = 1040;           // parameter block ends far below
#endif

static uint8_t nameChecksum(const char* s, uint8_t len) {
  uint8_t c = 0x5A;
  for (uint8_t i = 0; i < len; i++) c = (uint8_t)((c << 1 | c >> 7) ^ (uint8_t)s[i]);
  return c;
}

// Checks a name: max. 12 characters (UTF-8 aware), max. 24 bytes, no commas, no control characters
static bool nameValid(const char* s) {
  int bytes = 0, chars = 0;
  for (const unsigned char* p = (const unsigned char*)s; *p; p++) {
    if (*p < 0x20 || *p == ',' || *p == 0x7F) return false;
    if ((*p & 0xC0) != 0x80) chars++;                       // UTF-8 continuation bytes don't count
    bytes++;
  }
  return bytes <= 24 && chars <= 12;
}

static void nameSave() {
  uint8_t len = (uint8_t)strlen(droneName);
  int a = EE_NAME_ADDR;
  eeWrite(a++, 'N');
  eeWrite(a++, 'M');
  eeWrite(a++, len);
  for (int i = 0; i < 24; i++) eeWrite(a++, i < len ? (uint8_t)droneName[i] : 0);
  eeWrite(a, nameChecksum(droneName, len));
  eeCommit();
}

static bool nameLoad() {
  int a = EE_NAME_ADDR;
  if (EEPROM.read(a) != 'N' || EEPROM.read(a + 1) != 'M') return false;
  uint8_t len = EEPROM.read(a + 2);
  if (len > 24) return false;
  char b[25];
  for (int i = 0; i < len; i++) b[i] = (char)EEPROM.read(a + 3 + i);
  b[len] = '\0';
  if (EEPROM.read(a + 3 + 24) != nameChecksum(b, len) || !nameValid(b)) return false;
  memcpy(droneName, b, len + 1);
  return true;
}

// ---- Output ----
static void printParam(const Param& p) {
  reply("P,%s,%.6g,%.6g,%.6g,%.6g\n", p.name, *p.ptr, p.mn, p.mx, p.def);
}

static void printStatusHuman(Port& p) {
  portf(p, "I,roll %.1f pitch %.1f yaw %.1f | %s %s %s | R%u P%u T%u Y%u ARM%u MODE%u | M %.2f %.2f %.2f %.2f\n",
        roll_deg, pitch_deg, yaw_deg,
        armed ? "ARMED" : "disarmed", rcLinkOk() ? "link" : "NOLINK", angleMode ? "ANGLE" : "RATE",
        rc[CH_ROLL], rc[CH_PITCH], rc[CH_THR], rc[CH_YAW], rc[CH_ARM], rcModeUs(),
        motorCmd[0], motorCmd[1], motorCmd[2], motorCmd[3]);
  if (m5Used) portf(p, "I,M5 (" PIN_LBL "%d) %.2f\n", PIN_M5, motorCmd[4]);
  if (batPresent())
    portf(p, "I,Battery: %.2f V, %dS, %.2f V/cell%s\n", vbat, batCellCount(), batCellV(), batLow ? ", LOW" : "");
  else
    portf(p, "I,Battery: no voltage measured (voltage divider on " PIN_LBL "%d?)\n", PIN_VBAT);
  if (rxProto > 0.5f)
    portf(p, "I,CRSF telemetry: %s, %lu frames sent to " RCV_TX_TXT ", %lu skipped (buffer full)\n",
          rxTelem < 0.5f ? "off (rx_telem = 0)" : (rcLinkOk() ? "active" : "waiting for receiver"),
          (unsigned long)crsfTxSent, (unsigned long)crsfTxSkip);
#if !WOVFC_TEENSY
  portf(p, "I,Link ESP32 #2 (SPI): %s, %lu frames, %lu errors\n", linkUp() ? "connected" : "no connection",
        (unsigned long)linkFrames, (unsigned long)linkErrors);
#endif
  if (osdOn)
#if WOVFC_TEENSY
    portf(p, "I,OSD (Serial7, %dx%d): %s, %lu requests/s, %lu frames sent\n", osdCols, osdRows,
          osdConnected() ? "video transmitter connected" : "no requests from the video transmitter (TX7/RX7 crossed? wtfos msp-osd?)",
          (unsigned long)osdReqRate, (unsigned long)osdFrames);
#else
    portf(p, "I,OSD (via ESP32 #2, %dx%d): %s, %u requests/s, %lu frames sent\n", osdCols, osdRows,
          !linkUp() ? "no connection to ESP32 #2" :
          osdConnected() ? "video transmitter connected" : "no requests from the video transmitter (TX/RX crossed? wtfos msp-osd?)",
          (unsigned)linkEsp.osdReqRate, (unsigned long)linkEsp.osdFrames);
#endif
  if (planeMode)
    portf(p, "I,Airplane: forward flight only (%s)\n", activeFwMixer().name);
  else if (vtolEn > 0.5f)
    portf(p, "I,VTOL: input %.0f %%, fader %.0f %%, tilt angle %.1f deg, vehicle pitch %.1f deg\n",
          trCmd * 100.0f, trPos * 100.0f, trAngle, pitchBody);
}

// servo setpoint for display (-1..+1), as currently output
static float servoShown(int i) {
  if (stestServo == i + 1 && (int32_t)(millis() - stestUntil) < 0) return stestLevel;
  return servoCmd[i];
}

// ---------------------------------------------------------------------
// FLIGHT STATISTICS
// ---------------------------------------------------------------------
FlightStats flStat;
static uint32_t ovSec[5] = {0, 0, 0, 0, 0};   // overruns per loop section (see overrunNote)
static uint8_t  ovLogged = 0;

// ---- Flight report at disarm (sent to the ESP32, which writes a PDF to the SD card) ----
float reportArmedAt = 0;                        // flStat.armedS when this flight was armed
int   reportPending = 0;                         // remaining header/parameter lines (0 = idle)
float reportFlightS = 0;                         // armed time of the flight being reported

static void reportOnDisarm() {
  if (logReport < 0.5f) return;
  reportFlightS = flStat.armedS - reportArmedAt;
  if (reportFlightS < 3.0f) return;              // armed only briefly: no report
  reportPending = 2 + PARAM_COUNT + 1;           // header, time, all parameters, then the statistics
}

static void statsReset();
static void trStatsReset();
static void osdStatsOnDisarm();                 // OSD flight statistics (section 12d)
static void printStatsRaw();
static const MixerDef& activeMixer();
static const FwMixerDef& activeFwMixer();

// One line per control loop on the ESP32 port (only with room in the send buffer), then the statistics
static void reportPump() {
  if (armed) return;                              // configurator off while armed (resumes after disarming)
  if (reportPending <= 0) return;
  Port& p = ports[1];
  if (!p.io || p.io->availableForWrite() < 200) return;
  int idx = 2 + PARAM_COUNT + 1 - reportPending;
  if (idx == 0) {
    // airplane: the forward flight mixer is the layout, no VTOL part in the report
    portf(p, "R,%s,%s,%s,%d,%lu,%.1f,%s\n", FW_VERSION, planeMode ? activeFwMixer().name : activeMixer().name,
          (vtolEn > 0.5f && !planeMode) ? activeFwMixer().name : "-", (vtolEn > 0.5f && !planeMode) ? 1 : 0,
          (unsigned long)(millis() / 1000UL), reportFlightS, droneName);
  } else if (idx == 1) {
    // RT,<armed at>,<disarmed at>,<offset to UTC in min>  (local time, 0 = unknown; since v0.30)
    portf(p, "RT,%lu,%lu,%ld,%d\n", (unsigned long)armEpoch, (unsigned long)timeNow(), (long)tzMin, timeSrc);   // + source (v0.33)
  } else if (idx <= PARAM_COUNT + 1) {
    portf(p, "RP,%s,%g\n", PARAMS[idx - 2].name, (double)*PARAMS[idx - 2].ptr);
  } else {
    if (p.specPending > 0) return;               // statistics for this port still running: wait
    if (p.io->availableForWrite() < 1200) return;  // FS/FN/FT come in one go: wait for room, never lose a line
    Port* save = curPort;
    curPort = &p;
    printStatsRaw();                             // FS/FN/FT now, the rest via spectrumPump(), then OK,stats
    curPort = save;
  }
  reportPending--;
}

static void statsReset() {
  memset(&flStat, 0, sizeof(flStat));
  memset(ovSec, 0, sizeof(ovSec));
  evTotal = 0;
  trkN = 0; trkStepMs = 1000; trkLastMs = 0; trkOrigin = false;
  trStatsReset();
  spectrumReset();
  srReset();
  for (int a = 0; a < 3; a++)
    for (int i = 0; i < 3; i++) { flStat.dnMin[a][i] = 1e9f; flStat.dnMax[a][i] = 0; }
}

// ---- Transition statistics (VTOL) ----

static void logEvent(const char* text);          // section 11b: MSG record, only while logging

static void trStatsReset() {
  memset(&tstat, 0, sizeof(tstat));
  tstat.settleIdx = -1;
}

// Commit the finished fader movement as a transition (if it moved at least 5 %).
static void trCommit() {
  TrEvent& e = tstat.cur;
  if (fabsf(e.pos1 - e.pos0) < 0.05f) return;    // small correction / noise: not a transition
  bool fwd = e.pos1 > e.pos0;
  bool full = fwd ? (e.pos0 <= 0.001f && e.pos1 >= 0.999f) : (e.pos0 >= 0.999f && e.pos1 <= 0.001f);
  if (fwd) { tstat.nFwd++; if (full) { tstat.nFwdFull++; tstat.durFwdSum += e.dur; } }
  else     { tstat.nBack++; if (full) { tstat.nBackFull++; tstat.durBackSum += e.dur; } }
  if (e.pos1 > 0.001f && e.pos1 < 0.999f) tstat.nPart++;
  if (e.flags & 1) { tstat.nAbort++; e.settle = -5; e.bpS = e.bp1; }
  if (tstat.settleIdx >= 0 && tstat.ev[tstat.settleIdx].settle == -1) {   // previous one not settled yet
    tstat.ev[tstat.settleIdx].settle = -3;
    tstat.ev[tstat.settleIdx].bpS = e.bp0;
  }
  int idx = tstat.total % TR_EVT_MAX;
  tstat.ev[idx] = e;
  tstat.total++;
  evAdd(EV_TRANS, (int16_t)lroundf(e.pos0 * 100), (int16_t)lroundf(e.pos1 * 100));
  tstat.settleIdx = (e.settle == -1) ? idx : -1;
  tstat.settleT = 0;
  tstat.stillS = 0;
  char b[64];
  snprintf(b, sizeof(b), "Trans %s %.0f-%.0f%% %.1fs Pitch %.0f>%.0f Dev %.1f/%.1f%s", fwd ? "fwd" : "back",
           e.pos0 * 100.0f, e.pos1 * 100.0f, e.dur, e.bp0, e.bp1, e.devP, e.devR, (e.flags & 1) ? " ABORT" : "");
  logEvent(b);
}

static void trDeviation(TrEvent& e, float dp, float dr) {
  if (dp > e.devP) e.devP = dp;
  if (dr > e.devR) e.devR = dr;
  if (dp > tstat.devPMax) tstat.devPMax = dp;
  if (dr > tstat.devRMax) tstat.devRMax = dr;
}

// Call once per control loop (before the armed check of statsUpdate).
static void trStatsUpdate(float dt) {
  if (!vtolOn) { tstat.moving = false; tstat.prevPos = 0; tstat.settleIdx = -1; return; }
  if (!armed) {                                  // disarmed: an open movement is aborted, settling ends
    if (tstat.moving) { tstat.cur.flags |= 1; trCommit(); tstat.moving = false; }
    if (tstat.settleIdx >= 0 && tstat.ev[tstat.settleIdx].settle == -1) {
      tstat.ev[tstat.settleIdx].settle = -5;
      tstat.ev[tstat.settleIdx].bpS = pitchBody;
    }
    tstat.settleIdx = -1;
    tstat.prevPos = 0;
    return;
  }
  if (trPos >= 0.999f) tstat.tFw += dt;
  else if (trPos > 0.001f) tstat.tPart += dt;

  // deviation from the angle mode setpoint (control frame); not defined in rate mode
  float dp = fabsf(pitch_deg - angSp[1]);
  float dr = fabsf(roll_deg - angSp[0]);

  float d = trPos - tstat.prevPos;
  int8_t dir = d > 1e-6f ? 1 : (d < -1e-6f ? -1 : 0);
  if (tstat.moving) {
    if (dir == tstat.dir) {                      // still moving
      tstat.stopS = 0;
      tstat.cur.dur += dt;
      tstat.cur.pos1 = trPos;
      tstat.cur.ang1 = trAngle;
      tstat.cur.bp1 = pitchBody;
    } else if (dir == 0) {                       // paused: a short pause does not end it (potentiometer)
      tstat.stopS += dt;
    }
    if (dir == -tstat.dir || tstat.stopS >= 0.25f) {   // reversed or stopped: movement ends
      tstat.moving = false;
      tstat.cur.settle = angleMode ? -1 : -4;
      trCommit();
    }
  }
  if (!tstat.moving && dir != 0) {               // a new movement starts
    TrEvent& e = tstat.cur;
    memset(&e, 0, sizeof(e));
    e.t0 = flStat.armedS;
    e.pos0 = e.pos1 = tstat.prevPos;
    e.ang0 = e.ang1 = tstat.prevPos * trAngleMax();
    e.bp0 = e.bp1 = pitchBody;
    e.thrMin = e.thrMax = thrNorm;
    e.settle = -1;
    tstat.moving = true;
    tstat.dir = dir;
    tstat.stopS = 0;
    tstat.cur.dur += dt;
    tstat.cur.pos1 = trPos;
    tstat.cur.ang1 = trAngle;
  }
  if (tstat.moving) {
    TrEvent& e = tstat.cur;
    if (thrNorm < e.thrMin) e.thrMin = thrNorm;
    if (thrNorm > e.thrMax) e.thrMax = thrNorm;
    if (angleMode) trDeviation(e, dp, dr);
  }
  if (tstat.settleIdx >= 0) {                    // settling after the fader stopped
    TrEvent& e = tstat.ev[tstat.settleIdx];
    if (!angleMode) { e.settle = -4; e.bpS = pitchBody; tstat.settleIdx = -1; }
    else {
      trDeviation(e, dp, dr);
      tstat.settleT += dt;
      tstat.stillS = (dp < 5.0f && dr < 10.0f) ? tstat.stillS + dt : 0.0f;
      if (tstat.stillS >= 0.3f) {
        e.settle = tstat.settleT - 0.3f;
        if (e.settle < 0) e.settle = 0;
        e.bpS = pitchBody;
        if (e.settle > tstat.settleMax) tstat.settleMax = e.settle;
        tstat.settleIdx = -1;
      } else if (tstat.settleT > 5.0f) {
        e.settle = -2;
        e.bpS = pitchBody;
        tstat.settleMax = 5.0f;
        tstat.settleIdx = -1;
      }
    }
  }
  tstat.prevPos = trPos;
}

// Lines for the configurator: k = 0 -> FV (totals), k >= 1 -> FVE of the k-th stored transition (oldest first)
static void trPumpLine(Port& p, int k) {
  uint32_t n = tstat.total < (uint32_t)TR_EVT_MAX ? tstat.total : (uint32_t)TR_EVT_MAX;
  if (k == 0) {
    portf(p, "FV,%d,%.0f,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%lu\n",
          (int)vtolOn, transitionAngle, (unsigned long)tstat.total, (unsigned long)tstat.nFwd, (unsigned long)tstat.nBack,
          (unsigned long)tstat.nFwdFull, (unsigned long)tstat.nBackFull, (unsigned long)tstat.nPart,
          (unsigned long)tstat.nAbort, tstat.nFwdFull ? tstat.durFwdSum / tstat.nFwdFull : 0.0f,
          tstat.nBackFull ? tstat.durBackSum / tstat.nBackFull : 0.0f, tstat.tFw, tstat.tPart,
          tstat.devPMax, tstat.devRMax, tstat.settleMax, (unsigned long)n);
    return;
  }
  if ((uint32_t)k > n) return;
  uint32_t no = tstat.total - n + (uint32_t)k;         // 1-based number of the transition
  const TrEvent& e = tstat.ev[(no - 1) % TR_EVT_MAX];
  portf(p, "FVE,%lu,%.1f,%.2f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%d\n",
        (unsigned long)no, e.t0, e.dur, e.pos0, e.pos1, e.ang0, e.ang1, e.bp0, e.bp1, e.bpS,
        e.devP, e.devR, e.thrMin, e.thrMax, e.settle, (int)e.flags);
}

// Call once per control loop. loopUs = computation time of this pass.
static void IRAM_ATTR statsUpdate(float dt, bool link, uint32_t loopUs) {
  static bool wasArmed = false, wasLink = true;
  static bool wasAngle = false;
  static uint32_t linkLostMs = 0;
  uint32_t ms = millis();
  // battery at rest (disarmed): slow average, taken over at the first arming
  static float vRestF = 0;
  if (!armed && batPresent()) vRestF = vRestF <= 0 ? vbat : vRestF + (vbat - vRestF) * (dt / 1.0f);
  if (armed && !wasArmed) {
    flStat.armCount++; reportArmedAt = flStat.armedS; armEpoch = timeNow();
    if (flStat.vRest <= 0 && vRestF > 0) flStat.vRest = vRestF;
    evAdd(EV_ARM, angleMode ? 1 : 0, 0);
    wasAngle = angleMode;
    gpsOnArm();
  }
  if (!armed && wasArmed) {
    disarmEpoch = timeNow(); lastFlightS = flStat.armedS - reportArmedAt;
    evAdd(EV_DISARM, (int16_t)lroundf(lastFlightS), 0);
    reportOnDisarm();
    osdStatsOnDisarm();                          // flight statistics on the OSD for 30 s
  }
  if (armed && wasLink && !link) { flStat.linkLoss++; linkLostMs = ms; evAdd(EV_LINKLOST, 0, 0); logEvent("Link lost"); }
  if (armed && !wasLink && link && linkLostMs) {
    evAdd(EV_LINKBACK, (int16_t)((ms - linkLostMs) / 100 > 32000 ? 32000 : (ms - linkLostMs) / 100), 0);
    logEvent("Link back");
  }
  if (armed && angleMode != wasAngle) { evAdd(EV_MODE, angleMode ? 1 : 0, 0); logEvent(angleMode ? "Mode ANGLE" : "Mode RATE"); }
  wasAngle = angleMode;
  wasArmed = armed;
  wasLink = link;
  gpsStats(dt);
  trStatsUpdate(dt);
  spActive = armed && !lowThrottle;              // average spectrum only in flight
  srRecord(spActive);                            // setpoint/actual for the step response
  if (!armed) return;
  flStat.armedS += dt;
  if (batPresent()) {                            // battery while armed
    if (flStat.vMin == 0 || vbat < flStat.vMin) flStat.vMin = vbat;
    if (vbat > flStat.vMax) flStat.vMax = vbat;
    float cv = batCellV();
    if (cv > 0 && (flStat.cellMin == 0 || cv < flStat.cellMin)) flStat.cellMin = cv;
    if (batWarn > 0.05f && cv > 0 && cv < batWarn) flStat.lowS += dt;
    // voltage under load: motor average of the running motors
    float ls = 0; int ln = 0;
    for (int i = 0; i < 4; i++) if (motorCmd[i] > 0.0f) { ls += motorCmd[i]; ln++; }
    float load = ln ? ls / ln : 0;
    if (load >= 0.5f && (flStat.vLoad <= 0 || vbat < flStat.vLoad)) flStat.vLoad = vbat;
    if (load > flStat.loadMax) { flStat.loadMax = load; flStat.vAtLoadMax = vbat; }
  }
  if (curOn()) {                                 // current while armed (since v0.43)
    float a = curA > 0.0f ? curA : 0.0f;
    if (a > flStat.curMax) flStat.curMax = a;
    flStat.mahArm += a * dt * (1000.0f / 3600.0f);
    flStat.curAs += a * dt;
    flStat.curS += dt;
  }
  // max. acceleration (magnitude, g); shocks above 4 g go into the event list (at most one per second)
  {
    float am = sqrtf(accB[0] * accB[0] + accB[1] * accB[1] + accB[2] * accB[2]);
    if (am > flStat.accMax) { flStat.accMax = am; flStat.accMaxT = flStat.armedS - reportArmedAt; flStat.accMaxEp = timeNow(); }
    static uint32_t shockMs = 0;
    if (am > 4.0f && (uint32_t)(millis() - shockMs) > 1000) {
      shockMs = millis();
      evAdd(EV_SHOCK, (int16_t)lroundf(am * 10), 0);
      char b[40];
      snprintf(b, sizeof(b), "Impact %.1f g", am);
      logEvent(b);
    }
  }
  // CRSF link quality while armed
  if (rxProto > 0.5f && crsfLsMs && (uint32_t)(millis() - crsfLsMs) < 1000) {
    if (!flStat.lsSeen || crsfLq < flStat.lqMin) { flStat.lqMin = crsfLq; flStat.lqMinEp = timeNow(); }
    if (!flStat.lsSeen || crsfRssi < flStat.rssiMin) flStat.rssiMin = crsfRssi;
    flStat.lsSeen = 1;
    static bool lqLow = false;
    if (!lqLow && crsfLq < 50) { lqLow = true; evAdd(EV_LQLOW, crsfLq, crsfRssi); logEvent("Weak link (LQ < 50 %)"); }
    else if (lqLow && crsfLq >= 70) lqLow = false;
  }
  if (lowThrottle) return;

  // from here on: in flight
  flStat.flightS += dt;
  if (thrNorm > flStat.thrMax) flStat.thrMax = thrNorm;
  bool sat = false;
  for (int i = 0; i < 4; i++) {
    if (motorCmd[i] > flStat.motMax[i]) flStat.motMax[i] = motorCmd[i];
    if (motorCmd[i] >= 0.999f) sat = true;
  }
  if (sat) flStat.satS += dt;
  for (int a = 0; a < 3; a++) {
    float g = fabsf(gyroB[a]);
    if (g > flStat.gyroMax[a]) flStat.gyroMax[a] = g;
  }
  if (fabsf(roll_deg) > flStat.angMax[0]) flStat.angMax[0] = fabsf(roll_deg);
  if (fabsf(pitch_deg) > flStat.angMax[1]) flStat.angMax[1] = fabsf(pitch_deg);
  if (loopUs > flStat.loopMaxUs) flStat.loopMaxUs = loopUs;
  for (int a = 0; a < 3; a++) if (pidLimited[a]) flStat.limS[a] += dt;
  // Tracking error: setpoint rate minus actual rate; "manoeuvre" = setpoint above 30 deg/s
  flStat.tnAll++;
  for (int a = 0; a < 3; a++) {
    float e = rateSp[a] - gyroB[a];
    flStat.teAll[a] += (double)e * e;
    if (fabsf(rateSp[a]) > 30.0f) {
      flStat.teMan[a] += (double)e * e;
      flStat.tsMan[a] += (double)rateSp[a] * rateSp[a];
      flStat.tnMan[a]++;
    }
  }
  // Sustained full stick: setpoint at least 90 % of the max. rate with the same sign for more than 0.3 s.
  // The step response only covers 0..300 ms; this shows where the rate settles on long holds (e.g. pirouettes).
  // Roll/pitch only in RATE mode (ANGLE mode limits the rate), nothing during a transition.
  {
    static float hold[3] = {0, 0, 0};
    for (int a = 0; a < 3; a++) {
      float mx = a < 2 ? rateRP : rateYaw;
      bool full = trAngle == 0.0f && (a == 2 || !angleMode) && fabsf(rateSp[a]) >= 0.9f * mx;
      if (full && hold[a] != 0.0f && (rateSp[a] > 0) != (hold[a] > 0)) full = false;   // sign change = new hold
      if (!full) { hold[a] = 0; continue; }
      float h = fabsf(hold[a]) + dt;
      hold[a] = rateSp[a] > 0 ? h : -h;
      if (h > 0.3f) { flStat.hdS[a] += dt; flStat.hdSum[a] += gyroB[a] / rateSp[a] * dt; }
    }
  }
  if (loopUs > LOOP_US) flStat.overruns++;

  int cnt = (int)(dynCount + 0.5f);
  if (cnt > 3) cnt = 3;
  for (int a = 0; a < 3; a++) {
    for (int i = 0; i < cnt; i++) {
      float f = dnFreq[a][i];
      if (f <= 0.0f) continue;
      if (f < flStat.dnMin[a][i]) flStat.dnMin[a][i] = f;
      if (f > flStat.dnMax[a][i]) flStat.dnMax[a][i] = f;
      flStat.dnSum[a][i] += f;
      flStat.dnN[a][i]++;
    }
  }
}

// Readable for the serial monitor
static void printStats() {
  reply("I,--- Flight statistics (since power-up / stats reset) ---\n");
  reply("I,Armed: %lu times, %.1f s total, of which flight (throttle above idle) %.1f s\n",
        (unsigned long)flStat.armCount, flStat.armedS, flStat.flightS);
  reply("I,Max. throttle %.0f %%, max. motor M1 %.0f %%  M2 %.0f %%  M3 %.0f %%  M4 %.0f %%\n",
        flStat.thrMax * 100, flStat.motMax[0] * 100, flStat.motMax[1] * 100, flStat.motMax[2] * 100, flStat.motMax[3] * 100);
  reply("I,Motor saturation (one motor at 100 %%): %.2f s, link losses while armed: %lu\n",
        flStat.satS, (unsigned long)flStat.linkLoss);
  reply("I,Max. rate roll %.0f  pitch %.0f  yaw %.0f deg/s, max. tilt roll %.1f  pitch %.1f deg\n",
        flStat.gyroMax[0], flStat.gyroMax[1], flStat.gyroMax[2], flStat.angMax[0], flStat.angMax[1]);
  reply("I,Control loop time max. %lu us of %lu us, overruns: %lu\n",
        (unsigned long)flStat.loopMaxUs, (unsigned long)LOOP_US, (unsigned long)flStat.overruns);
  if (flStat.overruns)
    reply("I,  of which in section: 1 sensor+attitude %lu, 2 receiver/CRSF %lu, 3 transition %lu, 4 PID %lu, 5 output %lu\n",
          (unsigned long)ovSec[0], (unsigned long)ovSec[1], (unsigned long)ovSec[2], (unsigned long)ovSec[3],
          (unsigned long)ovSec[4]);
  reply("I,PID output at the limit: roll %.2f s, pitch %.2f s, yaw %.2f s\n", flStat.limS[0], flStat.limS[1], flStat.limS[2]);
  const char ax[3] = {'X', 'Y', 'Z'};
  bool any = false;
  for (int a = 0; a < 3; a++)
    for (int i = 0; i < 3; i++) {
      if (flStat.dnN[a][i] == 0) continue;
      any = true;
      reply("I,Dyn. notch sensor axis %c no. %d: min %.0f  mean %.0f  max %.0f Hz\n", ax[a], i + 1,
            flStat.dnMin[a][i], (float)(flStat.dnSum[a][i] / flStat.dnN[a][i]), flStat.dnMax[a][i]);
    }
  if (!any) reply("I,Dyn. notch: no values (dyn_count = 0 or not flown yet)\n");
  // Spectrum: strongest bin per axis, before and after the filters
  const float binHz = (float)LOOP_HZ / DN_N;
  for (int a = 0; a < 3; a++) {
    if (spCnt[0][a] == 0) { if (a == 0) reply("I,Spectrum: no data yet (only in flight)\n"); break; }
    int b60 = (int)(60.0f / binHz + 0.999f) - SP_K0;       // search vibration peak only from 60 Hz up (below: flight movements)
    if (b60 < 0) b60 = 0;
    int bm = b60;
    for (int b = b60 + 1; b < SP_BINS; b++) if (spectrumAmp(0, a, b) > spectrumAmp(0, a, bm)) bm = b;
    float rawA = spectrumAmp(0, a, bm), fA = spectrumAmp(1, a, bm);
    reply("I,Spectrum sensor axis %c: peak %.0f Hz, raw %.2f deg/s, filtered %.2f deg/s (%.0f %% less)\n",
          ax[a], (SP_K0 + bm) * binHz, rawA, fA, rawA > 0 ? (1.0f - fA / rawA) * 100.0f : 0.0f);
  }
  // Battery
  if (flStat.vMax > 0)
    reply("I,Battery armed: min %.2f V, max %.2f V, min %.2f V/cell (%dS), below bat_warn %.1f s\n",
          flStat.vMin, flStat.vMax, flStat.cellMin, batCellCount(), flStat.lowS);
  if (curOn())
    reply("I,Current: now %.1f A, max %.1f A, mean armed %.1f A, used armed %.0f mAh, since plug-in %.0f mAh%s\n",
          curA, flStat.curMax, flStat.curS > 0.5f ? flStat.curAs / flStat.curS : 0.0f, flStat.mahArm, batMah,
          batRemPct() >= 0.0f ? "" : " (bat_capacity 0: no remaining charge)");
  if (batRemPct() >= 0.0f) reply("I,Battery remaining: %.0f %% of %.0f mAh (charge at plug-in %.0f %%)\n", batRemPct(), batCapacity, batStartPct);
  // Transitions
  if (tstat.total > 0 || vtolOn) {
    reply("I,Transitions: %lu (forward %lu, back %lu), complete forward %lu (mean %.1f s), back %lu (mean %.1f s)\n",
          (unsigned long)tstat.total, (unsigned long)tstat.nFwd, (unsigned long)tstat.nBack,
          (unsigned long)tstat.nFwdFull, tstat.nFwdFull ? tstat.durFwdSum / tstat.nFwdFull : 0.0f,
          (unsigned long)tstat.nBackFull, tstat.nBackFull ? tstat.durBackSum / tstat.nBackFull : 0.0f);
    reply("I,Transitions: ended in between %lu, aborted %lu, forward flight %.1f s, partly tilted %.1f s\n",
          (unsigned long)tstat.nPart, (unsigned long)tstat.nAbort, tstat.tFw, tstat.tPart);
    reply("I,Transitions: max. deviation pitch %.1f deg, roll %.1f deg, max. settling time %.2f s\n",
          tstat.devPMax, tstat.devRMax, tstat.settleMax);
    uint32_t n = tstat.total < (uint32_t)TR_EVT_MAX ? tstat.total : (uint32_t)TR_EVT_MAX;
    for (uint32_t k = 1; k <= n; k++) {
      uint32_t no = tstat.total - n + k;
      const TrEvent& e = tstat.ev[(no - 1) % TR_EVT_MAX];
      reply("I,  #%lu %s %.0f->%.0f %% in %.1f s, pitch %.0f -> %.0f -> %.0f deg, dev. %.1f/%.1f, settling %.2f s\n",
            (unsigned long)no, e.pos1 > e.pos0 ? "fwd" : "back", e.pos0 * 100, e.pos1 * 100, e.dur,
            e.bp0, e.bp1, e.bpS, e.devP, e.devR, e.settle);
    }
  }
#if WOVFC_TEENSY
  // PID analysis
  srComputeSteps();
#else
  // PID analysis (step response computed on core 0; in flight the last result is shown)
  srStepsRequest();
  srStepsWait(armed ? 0 : 500);
#endif
  const char* an[3] = {"Roll", "Pitch", "Yaw"};
  for (int a = 0; a < 3; a++) {
    double rmsAll = flStat.tnAll ? sqrt(flStat.teAll[a] / flStat.tnAll) : 0;
    double rmsMan = flStat.tnMan[a] ? sqrt(flStat.teMan[a] / flStat.tnMan[a]) : 0;
    double spMan = flStat.tnMan[a] ? sqrt(flStat.tsMan[a] / flStat.tnMan[a]) : 0;
    reply("I,Tracking error %s: overall %.1f deg/s, in manoeuvres %.1f deg/s (%.0f %% of the target rate)\n", an[a],
          rmsAll, rmsMan, spMan > 0 ? rmsMan / spMan * 100.0 : 0.0);
    if (srWin[a] < 5) {
      reply("I,Step response %s: too few stick moves (%lu windows)\n", an[a], (unsigned long)srWin[a]);
      continue;
    }
    float peak, fin; int tp, t50;
    srMetrics(a, peak, tp, t50, fin);
    reply("I,Step response %s: %lu windows, 50 %% after %d ms, peak %.2f at %d ms (overshoot %.0f %%), final value %.2f\n",
          an[a], (unsigned long)srWin[a], t50, peak, tp, peak > 1 ? (peak - 1) * 100 : 0.0f, fin);
  }
}

// Machine-readable for the configurator
static void printStatsRaw() {
  reply("FS,%lu,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%lu,%.0f,%.0f,%.0f,%.1f,%.1f,%lu,%lu,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.1f\n",
        (unsigned long)flStat.armCount, flStat.armedS, flStat.flightS, flStat.thrMax,
        flStat.motMax[0], flStat.motMax[1], flStat.motMax[2], flStat.motMax[3], flStat.satS,
        (unsigned long)flStat.linkLoss, flStat.gyroMax[0], flStat.gyroMax[1], flStat.gyroMax[2],
        flStat.angMax[0], flStat.angMax[1], (unsigned long)flStat.loopMaxUs, (unsigned long)LOOP_US,
        (unsigned long)flStat.overruns, flStat.limS[0], flStat.limS[1], flStat.limS[2],
        flStat.vMin, flStat.vMax, batCellCount(), flStat.cellMin, flStat.lowS);
  // FD,<uptime s>,<armed time of the last flight s>,<armed at>,<disarmed at>,<offset to UTC min>  (since v0.32;
  // times in local seconds since 1970, 0 = unknown; while armed: disarmed at = now),
  // <time source: 0 unknown, 1 configurator, 2 GPS, 3 RTC> (since v0.33)
  reply("FD,%lu,%.1f,%lu,%lu,%ld,%d\n", (unsigned long)(millis() / 1000UL), armed ? flStat.armedS - reportArmedAt : lastFlightS,
        (unsigned long)armEpoch, (unsigned long)(armed ? timeNow() : disarmEpoch), (long)tzMin, timeSrc);
  for (int a = 0; a < 3; a++)
    for (int i = 0; i < 3; i++) {
      if (flStat.dnN[a][i] == 0) continue;
      reply("FN,%d,%d,%.0f,%.0f,%.0f,%lu\n", a, i + 1, flStat.dnMin[a][i],
            (float)(flStat.dnSum[a][i] / flStat.dnN[a][i]), flStat.dnMax[a][i], (unsigned long)flStat.dnN[a][i]);
    }
  for (int a = 0; a < 3; a++) {
    reply("FT,%d,%.2f,%.2f,%.2f,%.1f\n", a,
          flStat.tnAll ? sqrt(flStat.teAll[a] / flStat.tnAll) : 0.0,
          flStat.tnMan[a] ? sqrt(flStat.teMan[a] / flStat.tnMan[a]) : 0.0,
          flStat.tnMan[a] ? sqrt(flStat.tsMan[a] / flStat.tnMan[a]) : 0.0,
          flStat.tnMan[a] / (double)LOOP_HZ);
  }
#if WOVFC_TEENSY
  srComputeSteps();
#else
  srStepsRequest();                              // computed on core 0; spectrumPump waits for it before the FR lines
#endif
  // Spectrum, step response, transition statistics, extra/GPS/track/events follow in portions via spectrumPump(),
  // then "OK,stats"
  curPort->specPending = PUMP_LINES_TOTAL + TR_PUMP_LINES + X_PUMP_LINES + 1;
}


// "pdump" in portions: at most one parameter line per port per control loop, only with room in the send buffer
static void paramPump() {
  if (armed) return;                              // configurator off while armed (resumes after disarming)
  for (int i = 0; i < 2; i++) {
    Port& p = ports[i];
    if (p.paramPending <= 0) continue;
    if (p.io->availableForWrite() < 120) continue;
    int idx = PARAM_COUNT + 2 - p.paramPending;
    if (idx == PARAM_COUNT) {
      portf(p, "N,name_drone,%s\n", droneName);
      p.paramPending--;
      continue;
    }
    if (idx > PARAM_COUNT) {
      portf(p, "OK,dump,%d\n", PARAM_COUNT);
      p.paramPending = 0;
      continue;
    }
    const Param& q = PARAMS[idx];
    portf(p, "P,%s,%.6g,%.6g,%.6g,%.6g\n", q.name, *q.ptr, q.mn, q.mx, q.def);
    p.paramPending--;
  }
}

// At most one line per port per control loop, and only if there is enough room in the send buffer
static void spectrumPump() {
  if (armed) return;                              // configurator off while armed (resumes after disarming)
  for (int i = 0; i < 2; i++) {
    Port& p = ports[i];
    if (p.specPending <= 0) continue;
    if (p.io->availableForWrite() < 200) continue;
    int line = PUMP_LINES_TOTAL + TR_PUMP_LINES + X_PUMP_LINES + 1 - p.specPending;
    if (line >= PUMP_LINES_TOTAL && line < PUMP_LINES_TOTAL + TR_PUMP_LINES) {   // transition statistics
      trPumpLine(p, line - PUMP_LINES_TOTAL);
      p.specPending--;
      continue;
    }
    if (line >= PUMP_LINES_TOTAL + TR_PUMP_LINES && line < PUMP_LINES_TOTAL + TR_PUMP_LINES + X_PUMP_LINES) {   // FX/FG/FGT/FE
      xPumpLine(p, line - PUMP_LINES_TOTAL - TR_PUMP_LINES);
      p.specPending--;
      continue;
    }
    if (line >= PUMP_LINES_TOTAL + TR_PUMP_LINES + X_PUMP_LINES) {
      portf(p, "OK,stats\n");
      p.specPending = 0;
      continue;
    }
    if (line >= SP_LINES_TOTAL) {                          // step response
#if !WOVFC_TEENSY
      if (!srStepsDone && (uint32_t)(millis() - srStepsReqMs) < 1000) continue;   // core 0 still computing
#endif
      int l2 = line - SP_LINES_TOTAL;
      int a = l2 / SR_LINES_PER, part = l2 % SR_LINES_PER;
      int n0 = part * SR_PER_LINE;
      char buf[200];
      int n = snprintf(buf, sizeof(buf), "FR,%d,%lu,%d", a, (unsigned long)srWin[a], n0);
      for (int i = n0; i < n0 + SR_PER_LINE && i < SR_OUT && n < (int)sizeof(buf) - 10; i++)
        n += snprintf(buf + n, sizeof(buf) - n, ",%.3f", srStep[a][i]);
      portf(p, "%s\n", buf);
      p.specPending--;
      continue;
    }
    int spec = line / SP_LINES_PER, part = line % SP_LINES_PER;
    int sig = spec / 3, a = spec % 3;
    int b0 = part * SP_PER_LINE;
    int b1 = b0 + SP_PER_LINE;
    if (b1 > SP_BINS) b1 = SP_BINS;
    char buf[200];
    int n = snprintf(buf, sizeof(buf), "FP,%d,%d,%d,%.4f,%lu", sig, a, SP_K0 + b0, (float)LOOP_HZ / DN_N,
                     (unsigned long)spCnt[sig][a]);
    for (int b = b0; b < b1 && n < (int)sizeof(buf) - 12; b++)
      n += snprintf(buf + n, sizeof(buf) - n, ",%.3g", spectrumAmp(sig, a, b));
    portf(p, "%s\n", buf);
    p.specPending--;
  }
}

// First active notch frequency of a sensor axis for display (0 = off/no peak found yet)
static float dynShown(int a) {
  if (dynCount < 0.5f) return 0.0f;
  return dnFreq[a][0];
}

// Receiver channel of the transition input in us (transition_ch), for the live display
static uint16_t transitionChUs() {
  int ch = (int)(transitionCh + 0.5f) - 1;
  return (ch >= 0 && ch < 16) ? rc[ch] : 0;
}

static void streamUpdate() {
  if (armed) return;                              // configurator off while armed (resumes after disarming)
  uint32_t now = millis();
  for (int i = 0; i < 2; i++) {
    Port& p = ports[i];
    if (p.streamMode == 0) continue;
    if ((uint32_t)(now - p.lastStreamMs) < 100) continue;          // 10 Hz
    p.lastStreamMs = now;
    if (p.io->availableForWrite() < 512) continue;                 // never block when nobody is listening
    if (p.streamMode == 1) {
      portf(p, "T,%lu,%.2f,%.2f,%.2f,%d,%d,%d,%u,%u,%u,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f,%.0f,%.3f,%.3f,%.1f,%u,%.2f,%d,%d\n",
            (unsigned long)now, roll_deg, pitch_deg, yaw_deg,
            (int)armed, (int)rcLinkOk(), (int)angleMode,
            rc[0], rc[1], rc[2], rc[3], rc[4], rcModeUs(),          // 6th value: mode switch channel (mode_ch)
            motorCmd[0], motorCmd[1], motorCmd[2], motorCmd[3],
            gyroB[0], gyroB[1], gyroB[2],
            servoShown(0), servoShown(1), servoShown(2), servoShown(3),
            dynShown(0), dynShown(1), dynShown(2),
            trCmd, trPos, trAngle, transitionChUs(),
            batPresent() ? vbat : 0.0f, batCellCount(), (int)batLow);
      if (m5Used) portf(p, "TM,%.3f\n", motorCmd[4]);            // since v0.37: forward motor M5 (quad plane)
      if (osdOn) {                                                  // since v0.38: OSD link, requests/s, OSD switch (us, 0 = none)
        int oc = (int)(osdCh + 0.5f);
#if WOVFC_TEENSY
        portf(p, "TO,%d,%lu,%u,%d\n", (int)osdConnected(), (unsigned long)osdReqRate, (unsigned)(oc >= 6 && oc <= 16 ? rc[oc - 1] : 0),
#else
        portf(p, "TO,%d,%lu,%u,%d\n", (int)osdConnected(), (unsigned long)linkEsp.osdReqRate, (unsigned)(oc >= 6 && oc <= 16 ? rc[oc - 1] : 0),
#endif
              (int)osdDemo);                                       // + OSD demo running (0/1)
      }
      // since v0.33: GPS (fix 0..3, satellites, speed m/s, distance from home m, height above home m), CRSF LQ % / RSSI dBm
      bool ls = rxProto > 0.5f && crsfLsMs && (uint32_t)(now - crsfLsMs) < 1000;
      // since v0.43 three more fields: current (A, -1 = no sensor), used since plug-in (mAh), remaining charge (%, -1 = unknown)
      portf(p, "TG,%d,%d,%.1f,%.0f,%.1f,%d,%d,%d,%d,%.1f,%.0f,%.0f\n", gps.fix, gps.sats, gps.spd, homeSet ? gpsDist : -1.0f, homeSet ? gpsAltRel : 0.0f,
            ls ? crsfLq : -1, ls ? crsfRssi : 0, (int)homeSet, ledState,      // + LED state (section 12b)
            curOn() ? curA : -1.0f, batMah, batRemPct());
    } else {
      printStatusHuman(p);
    }
  }
}

// =====================================================================
// 11e. GPS (u-blox, since v0.33), EVENT LIST, EXTRA STATISTICS
// =====================================================================
// GPS: GPS TX -> GPS RX pin of the FC, GPS RX <- GPS TX pin of the FC (see PIN ASSIGNMENT), 5 V and GND. No compass yet.
// Start: the FC searches the baud rate (115200, 57600, 38400, 9600) by listening for valid NMEA sentences or UBX
// frames. If the module sends NMEA, it is switched to UBX NAV-PVT at 10 Hz and 115200 baud: for u-blox M8 with
// CFG-PRT/CFG-MSG/CFG-RATE, for u-blox M10 with CFG-VALSET (RAM only, nothing is stored in the module). Modules that
// do not accept this keep working with NMEA (GGA + RMC). Without data for 5 s the search starts again.
// Home = position at arming (3D fix, at least 5 satellites); without a fix at arming: the first such fix in flight.

#if WOVFC_TEENSY
static uint8_t gpsRxBuf[512];
static uint8_t gpsTxBuf[256];
#else
static bool    gpsUartOn = false;       // UART2 opened (gps_en)
#endif
static const uint32_t GPS_BAUDS[4] = {115200, 57600, 38400, 9600};
static uint8_t  gpsBaudIdx = 0;
static uint32_t gpsStepMs = 0;          // start of the current search / configuration step
static uint8_t  gpsCfgStep = 0;
static bool     gpsCfgTried = false;    // configuration already tried once (do not loop)
static bool     gpsSawNmea = false, gpsSawUbx = false;
static uint8_t  gpsLastFix = 0;
// counters for "gpstest" (since power-up)
static uint32_t gpsBytes = 0, gpsUbxOk = 0, gpsUbxErr = 0, gpsNmeaOk = 0, gpsNmeaErr = 0;

static_assert(X_PUMP_LINES == 2 + TRK_LINES + EV_MAX, "X_PUMP_LINES does not match TRK_LINES / EV_MAX");

static void evAdd(uint8_t type, int16_t a, int16_t b) {
  EvEntry& e = evBuf[evTotal % EV_MAX];
  e.ms = millis(); e.ep = timeNow(); e.type = type; e.a = a; e.b = b;
  evTotal++;
}

// Events recorded before the time was known get their local time afterwards (from their millis stamp)
static void evFixEpochs(uint32_t now) {
  uint32_t ms = millis();
  int n = evTotal < EV_MAX ? evTotal : EV_MAX;
  for (int i = 0; i < n; i++)
    if (evBuf[i].ep == 0) evBuf[i].ep = now - (ms - evBuf[i].ms) / 1000UL;
}

// ---- UBX ----
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* pl, uint16_t n) {
  uint8_t h[6] = {0xB5, 0x62, cls, id, (uint8_t)(n & 0xFF), (uint8_t)(n >> 8)};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a += h[i]; b += a; }
  for (int i = 0; i < n; i++) { a += pl[i]; b += a; }
  GPS_SERIAL.write(h, 6);
  if (n) GPS_SERIAL.write(pl, n);
  uint8_t ck[2] = {a, b};
  GPS_SERIAL.write(ck, 2);
}
static void put32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// switch the module to UBX NAV-PVT, 10 Hz; withBaud: also to 115200 baud
static void gpsConfigure(bool withBaud) {
  // u-blox M10 (and M9): CFG-VALSET, layer RAM
  uint8_t v[64]; int n = 0;
  v[n++] = 0; v[n++] = 1; v[n++] = 0; v[n++] = 0;             // version 0, layer RAM, reserved
  auto key = [&](uint32_t k) { put32(&v[n], k); n += 4; };
  if (withBaud) { key(0x40520001); put32(&v[n], 115200); n += 4; }   // CFG-UART1-BAUDRATE
  key(0x10740001); v[n++] = 1;                                // CFG-UART1OUTPROT-UBX = 1
  key(0x10740002); v[n++] = 0;                                // CFG-UART1OUTPROT-NMEA = 0
  key(0x20910007); v[n++] = 1;                                // CFG-MSGOUT-UBX_NAV_PVT_UART1 = 1
  key(0x30210001); v[n++] = 100; v[n++] = 0;                  // CFG-RATE-MEAS = 100 ms
  ubxSend(0x06, 0x8A, v, (uint16_t)n);
  if (withBaud) {
    // u-blox M8: CFG-PRT UART1, 8N1, 115200, in UBX+NMEA, out UBX
    uint8_t prt[20] = {1, 0, 0, 0, 0xD0, 0x08, 0, 0, 0, 0, 0, 0, 0x03, 0, 0x01, 0, 0, 0, 0, 0};
    put32(&prt[8], 115200);
    ubxSend(0x06, 0x00, prt, 20);
  } else {
    uint8_t msg[3] = {0x01, 0x07, 1};                         // CFG-MSG: NAV-PVT every solution
    ubxSend(0x06, 0x01, msg, 3);
    uint8_t rate[6] = {100, 0, 1, 0, 1, 0};                   // CFG-RATE: 100 ms, 1 cycle, GPS time
    ubxSend(0x06, 0x08, rate, 6);
  }
}

// NAV-SAT (list of all tracked satellites with signal strength) once per second on / off. Only during "gpstest",
// so the line is not loaded with ~500 bytes/s in flight. Sent for M10 (CFG-VALSET) and M8 (CFG-MSG); the module
// ignores the one it does not understand.
static void gpsSatOut(bool on) {
  uint8_t v[16]; int n = 0;
  v[n++] = 0; v[n++] = 1; v[n++] = 0; v[n++] = 0;             // version 0, layer RAM
  put32(&v[n], 0x20910016); n += 4;                           // CFG-MSGOUT-UBX_NAV_SAT_UART1
  v[n++] = on ? 10 : 0;                                       // every 10th solution = 1 Hz
  ubxSend(0x06, 0x8A, v, (uint16_t)n);
  uint8_t msg[3] = {0x01, 0x35, (uint8_t)(on ? 10 : 0)};     // M8: CFG-MSG NAV-SAT
  ubxSend(0x06, 0x01, msg, 3);
}

static void gpsSolution(uint8_t fix, uint8_t sats, int32_t lat, int32_t lon, float alt, float spd, float crs, float velD, float hAcc) {
  gps.fix = fix; gps.sats = sats; gps.lat = lat; gps.lon = lon; gps.altM = alt;
  gps.spd = spd; gps.crs = crs; gps.velD = velD; gps.hAcc = hAcc;
  gps.lastMs = millis();
  gps.solutions++;
}

static uint8_t  ubxBuf[100];
static uint16_t ubxLen = 0, ubxPos = 0;
static uint8_t  ubxState = 0, ubxCls = 0, ubxId = 0, ubxA = 0, ubxB = 0;
// NAV-SAT is parsed while it arrives (up to 8 + 12 * 60 bytes, larger than ubxBuf) and taken over at a valid checksum
struct SatInfo { uint8_t vis, used, strong, best, avg, gnss[7]; uint32_t ms; };
static SatInfo  satInfo = {};                                // last complete NAV-SAT (ms = 0: none yet)
static SatInfo  satTmp;
static uint16_t satSum;
static uint8_t  satBlk[12];
static bool ubxIsSat() { return ubxCls == 0x01 && ubxId == 0x35; }
static void satByte(uint16_t pos, uint8_t c) {
  if (pos == 0) { satTmp = SatInfo{}; satSum = 0; }
  if (pos < 8) return;
  uint16_t k = (pos - 8) % 12;
  satBlk[k] = c;
  if (k != 11) return;
  uint8_t g = satBlk[0], cno = satBlk[2];                   // gnssId, C/N0 in dBHz
  if (cno == 0) return;                                     // tracked in the almanac only, no signal
  satTmp.vis++;
  satSum += cno;
  if (cno > satTmp.best) satTmp.best = cno;
  if (cno >= 30) satTmp.strong++;
  if (satBlk[8] & 0x08) satTmp.used++;                      // flags bit 3: used for navigation
  if (g < 7) satTmp.gnss[g]++;
}
static int32_t  rd32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)); }

// ---- Date and time from the GPS ----
// The GPS delivers UTC (often already before the position fix). Unless the configurator has set the clock, the
// FC takes it over once per power-up, with the time zone from time_zone / time_dst (the configurator knows the
// phone's zone and has priority). Flights that started without a known time get their arm time afterwards.
static uint32_t gpsUtc = 0, gpsUtcMs = 0;           // last valid GPS time (UTC s) and when it arrived

static bool euDst(uint32_t utc) {                   // EU summer time: last Sunday in March 01:00 UTC to last Sunday in October
  int y, m, d;
  civilFromDays((int32_t)(utc / 86400UL), y, m, d);
  auto lastSun = [](int yy, int mm) {               // days since 1970 of the last Sunday of a month with 31 days
    int32_t dd = daysFromCivil(yy, mm, 31);
    return dd - (int32_t)((dd + 4) % 7);            // 1970-01-01 was a Thursday (weekday 4, Sunday = 0)
  };
  uint32_t a = (uint32_t)lastSun(y, 3) * 86400UL + 3600UL, b = (uint32_t)lastSun(y, 10) * 86400UL + 3600UL;
  return utc >= a && utc < b;
}

static void gpsTime(uint32_t utc) {
  if (utc < 1704067200UL || utc > 4102444800UL) return;
  gpsUtc = utc; gpsUtcMs = millis();
  if (timeSrc == 1 || timeSrc == 2) return;           // configurator has priority; GPS only once per power-up
  int32_t tz = (int32_t)lroundf(timeZone * 60.0f) + ((timeDst > 0.5f && euDst(utc)) ? 60 : 0);
  rtc_set(utc + tz * 60L);
  tzMin = tz;
  timeSynced = true;
  timeSrc = 2;
  uint32_t now = timeNow();
  if (armed && armEpoch == 0) armEpoch = now - (uint32_t)(flStat.armedS - reportArmedAt);   // flight already running
  evFixEpochs(now);
  timeSendEsp();
  logDateMsg();
}

static void ubxFrame() {
  gpsSawUbx = true;
  if (ubxIsSat()) {
    satTmp.avg = satTmp.vis ? (uint8_t)(satSum / satTmp.vis) : 0;
    satTmp.ms = millis();
    satInfo = satTmp;
    return;
  }
  if (ubxCls == 0x01 && ubxId == 0x07 && ubxLen >= 92) {          // NAV-PVT
    const uint8_t* p = ubxBuf;
    uint8_t ft = p[20], ok = p[21] & 1;
    uint8_t fix = !ok ? 1 : (ft == 3 || ft == 4) ? 3 : (ft == 2 ? 2 : 1);
    gpsSolution(fix, p[23], rd32(p + 28), rd32(p + 24), rd32(p + 36) * 0.001f, rd32(p + 60) * 0.001f,
                rd32(p + 64) * 1e-5f, rd32(p + 56) * 0.001f, (uint32_t)rd32(p + 40) * 0.001f);
    gps.hdop = (p[76] | (p[77] << 8)) * 0.01f;                // position DOP
    if (gps.mode != 3) gps.mode = 3;
    // date and time: valid date + valid time + fully resolved
    if ((p[11] & 0x07) == 0x07) {
      int yy = p[4] | (p[5] << 8);
      gpsTime((uint32_t)daysFromCivil(yy, p[6], p[7]) * 86400UL + p[8] * 3600UL + p[9] * 60UL + p[10]);
    }
  }
}

static void ubxByte(uint8_t c) {
  switch (ubxState) {
    case 0: if (c == 0xB5) ubxState = 1; break;
    case 1: ubxState = (c == 0x62) ? 2 : 0; break;
    case 2: ubxCls = c; ubxA = c; ubxB = c; ubxState = 3; break;
    case 3: ubxId = c; ubxA += c; ubxB += ubxA; ubxState = 4; break;
    case 4: ubxLen = c; ubxA += c; ubxB += ubxA; ubxState = 5; break;
    case 5: ubxLen |= (uint16_t)c << 8; ubxA += c; ubxB += ubxA; ubxPos = 0;
            ubxState = (ubxLen > sizeof(ubxBuf) && !(ubxIsSat() && ubxLen <= 8 + 12 * 80)) ? 0 : (ubxLen ? 6 : 7); break;
    case 6: if (ubxIsSat()) satByte(ubxPos, c); else ubxBuf[ubxPos] = c;
            ubxPos++; ubxA += c; ubxB += ubxA; if (ubxPos >= ubxLen) ubxState = 7; break;
    case 7: if (c == ubxA) ubxState = 8; else { ubxState = 0; gpsUbxErr++; } break;
    case 8: if (c == ubxB) { gpsUbxOk++; ubxFrame(); } else gpsUbxErr++; ubxState = 0; break;
  }
}

// ---- NMEA (GGA + RMC) ----
static char     nmBuf[100];
static uint8_t  nmLen = 0;
static float    nmSpd = 0, nmCrs = 0;
static int32_t nmDeg(const char* s, const char* hemi, int degDigits) {      // ddmm.mmmm -> deg * 1e7
  if (!s[0]) return 0;
  double v = atof(s);
  int d = (int)(v / 100.0);
  double m = v - d * 100.0;
  double deg = d + m / 60.0;
  if (hemi[0] == 'S' || hemi[0] == 'W') deg = -deg;
  (void)degDigits;
  return (int32_t)llround(deg * 1e7);
}
static void nmeaLine() {
  // checksum
  char* star = strchr(nmBuf, '*');
  if (!star || nmBuf[0] != '$') return;
  uint8_t cs = 0;
  for (char* q = nmBuf + 1; q < star; q++) cs ^= (uint8_t)*q;
  if ((uint8_t)strtoul(star + 1, nullptr, 16) != cs) { gpsNmeaErr++; return; }
  gpsNmeaOk++;
  *star = 0;
  gpsSawNmea = true;
  char* f[20]; int n = 0;
  char* q = nmBuf;
  while (n < 20) { f[n++] = q; char* c = strchr(q, ','); if (!c) break; *c = 0; q = c + 1; }
  if (n < 1 || strlen(f[0]) < 6) return;
  const char* t = f[0] + 3;
  if (strcmp(t, "RMC") == 0 && n >= 9) {
    nmSpd = atof(f[7]) * 0.514444f;
    nmCrs = atof(f[8]);
    // time hhmmss.ss (1), status A (2), date ddmmyy (9)
    if (n >= 10 && f[2][0] == 'A' && strlen(f[1]) >= 6 && strlen(f[9]) == 6 && gps.mode != 3) {
      auto d2 = [](const char* c) { return (c[0] - '0') * 10 + (c[1] - '0'); };
      gpsTime((uint32_t)daysFromCivil(2000 + d2(f[9] + 4), d2(f[9] + 2), d2(f[9])) * 86400UL +
              d2(f[1]) * 3600UL + d2(f[1] + 2) * 60UL + d2(f[1] + 4));
    }
  } else if (strcmp(t, "GGA") == 0 && n >= 10) {
    int q2 = atoi(f[6]), sats = atoi(f[7]);
    uint8_t fix = q2 <= 0 ? 1 : (sats >= 4 ? 3 : 2);
    if (gps.mode != 3) {                                   // UBX has priority
      gpsSolution(fix, (uint8_t)sats, nmDeg(f[2], f[3], 2), nmDeg(f[4], f[5], 3), atof(f[9]), nmSpd, nmCrs, 0, 0);
      gps.hdop = atof(f[8]);
    }
  }
}
static void nmeaByte(uint8_t c) {
  if (c == '$') { nmLen = 0; nmBuf[nmLen++] = '$'; return; }
  if (nmLen == 0) return;
  if (c == '\r' || c == '\n') { nmBuf[nmLen] = 0; nmeaLine(); nmLen = 0; return; }
  if (nmLen < sizeof(nmBuf) - 1) nmBuf[nmLen++] = (char)c; else nmLen = 0;
}

static void gpsBaud(uint32_t b) {
#if WOVFC_TEENSY
  GPS_SERIAL.end();
  GPS_SERIAL.begin(b);
#else
  if (!gpsUartOn) {
    GPS_SERIAL.setRxBufferSize(1024);                         // before begin()
    GPS_SERIAL.setTxBufferSize(256);
    GPS_SERIAL.begin(b, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    gpsUartOn = true;
  } else {
    GPS_SERIAL.updateBaudRate(b);                             // faster than end() + begin() during the search
    while (GPS_SERIAL.available()) GPS_SERIAL.read();
  }
#endif
  gps.baud = b;
  gpsSawNmea = gpsSawUbx = false;
  gpsStepMs = millis();
}

// Call once per control loop: reads at most 200 bytes, runs the search / configuration
static void gpsUpdate() {
  uint32_t ms = millis();
  if (gpsEn < 0.5f) {
#if WOVFC_TEENSY
    if (gps.baud) { GPS_SERIAL.end(); gps = GpsState{}; }
#else
    if (gps.baud) { GPS_SERIAL.end(); gpsUartOn = false; gps = GpsState{}; }
#endif
    return;
  }
  if (!gps.baud) { gpsBaudIdx = 0; gps.mode = 0; gpsCfgTried = false; gpsBaud(GPS_BAUDS[0]); }
  for (int k = 0; k < 200 && GPS_SERIAL.available(); k++) {
    uint8_t c = (uint8_t)GPS_SERIAL.read();
    gpsBytes++;
    ubxByte(c);
    nmeaByte(c);
  }
  uint32_t dt = ms - gpsStepMs;
  if (gps.mode == 0) {                                        // searching the baud rate
    if (gpsSawUbx && gps.mode == 0) gps.mode = 3;
    if (gpsSawNmea) {
      if (!gpsCfgTried) { gps.mode = 1; gpsCfgStep = 0; gpsStepMs = ms; }
      else gps.mode = 2;                                      // configuration did not work before: stay with NMEA
    } else if (dt > 1200) {
      gpsBaudIdx = (gpsBaudIdx + 1) % 4;
      gpsBaud(GPS_BAUDS[gpsBaudIdx]);
    }
  } else if (gps.mode == 1) {                                 // configuring
    if (gpsCfgStep == 0) { gpsConfigure(true); gpsCfgStep = 1; gpsStepMs = ms; }
    else if (gpsCfgStep == 1 && dt > 150) { gpsBaud(115200); gpsConfigure(false); gpsCfgStep = 2; }
    else if (gpsCfgStep == 2 && dt > 300) { gpsConfigure(false); gpsCfgStep = 3; }   // once more (first one may be lost)
    else if (gpsCfgStep == 3) {
      if (gpsSawUbx) { gps.mode = 3; gpsCfgTried = true; logAll("I,GPS: u-blox UBX 10 Hz, 115200 baud\n"); }
      else if (dt > 2500) {                                   // no answer: search again, then accept NMEA
        gpsCfgTried = true;
        gps.mode = 0;
        gpsBaudIdx = 0;
        gpsBaud(GPS_BAUDS[0]);
      }
    }
  } else {                                                    // running (NMEA or UBX)
    static uint32_t reported = 0;
    if (gps.baud != reported) { reported = gps.baud; if (gps.mode == 2) logAll("I,GPS: NMEA, %lu baud\n", (unsigned long)gps.baud); }
    if (gps.lastMs && ms - gps.lastMs > 5000) {               // module gone: search again
      gps.fix = 0; gps.mode = 0; gpsCfgTried = false; gpsBaudIdx = 0; gpsBaud(GPS_BAUDS[0]);
    } else if (!gps.lastMs && dt > 5000) {
      gps.mode = 0; gpsBaudIdx = 0; gpsBaud(GPS_BAUDS[0]);
    }
  }
  if (gps.lastMs && ms - gps.lastMs > 2000) gps.fix = 0;
  // fix changes while armed -> event list
  if (armed && gps.fix != gpsLastFix) {
    if (gps.fix == 3 && gpsLastFix < 3) { evAdd(EV_GPSFIX, gps.sats, 0); logEvent("GPS 3D fix"); }
    else if (gpsLastFix == 3 && gps.fix < 3) { evAdd(EV_GPSLOST, gps.fix, 0); logEvent("GPS fix lost"); }
  }
  gpsLastFix = gps.fix;
  gpsTestPump();
}

// metres east / north of (lat0, lon0)
static void gpsOffset(int32_t lat0, int32_t lon0, int32_t lat, int32_t lon, float& e, float& n) {
  const double k = 0.0111319490793;                           // metres per 1e-7 degree at the equator
  n = (float)((double)(lat - lat0) * k);
  e = (float)((double)(lon - lon0) * k * cos((double)lat0 * 1e-7 * 0.017453292519943295));
}

static bool gpsHomeOk() { return gps.fix == 3 && gps.sats >= 5; }
static void gpsSetHome(bool late) {
  homeSet = true; homeLat = gps.lat; homeLon = gps.lon; homeAlt = gps.altM;
  if (!trkOrigin) { trkOrigin = true; trkLat0 = homeLat; trkLon0 = homeLon; }
  evAdd(EV_HOME, gps.sats, late ? 1 : 0);
  logEvent(late ? "Home set (after arming)" : "Home set");
}
static void gpsOnArm() {
  homeSet = false;
  if (gpsHomeOk()) gpsSetHome(false);
}

// statistics while armed (called from statsUpdate)
static void gpsStats(float dt) {
  (void)dt;
  static int32_t pLat = 0, pLon = 0;
  static bool pOk = false;
  if (!armed) { pOk = false; return; }
  if (gps.fix == 0) return;
  if (!flStat.gSeen) { flStat.gSeen = 1; flStat.gSatMin = gps.sats; flStat.gSatMax = gps.sats; }
  if (gps.sats < flStat.gSatMin) flStat.gSatMin = gps.sats;
  if (gps.sats > flStat.gSatMax) flStat.gSatMax = gps.sats;
  if (gps.fix < 3) return;
  if (!homeSet && gpsHomeOk()) gpsSetHome(true);
  if (gps.spd > flStat.gSpdMax) { flStat.gSpdMax = gps.spd; flStat.gSpdMaxEp = timeNow(); }
  if (!homeSet) return;
  float e, n;
  gpsOffset(homeLat, homeLon, gps.lat, gps.lon, e, n);
  gpsDist = sqrtf(e * e + n * n);
  gpsAltRel = gps.altM - homeAlt;
  if (gpsDist > flStat.gDistMax) { flStat.gDistMax = gpsDist; flStat.gDistMaxEp = timeNow(); }
  if (gpsAltRel > flStat.gAltMax) flStat.gAltMax = gpsAltRel;
  // path: sum of the steps between solutions (steps below 1 m are noise, above 100 m an error)
  static uint32_t lastSol = 0;
  if (gps.solutions != lastSol) {
    lastSol = gps.solutions;
    if (pOk) {
      float de, dn;
      gpsOffset(pLat, pLon, gps.lat, gps.lon, de, dn);
      float st = sqrtf(de * de + dn * dn);
      if (st >= 1.0f && st < 100.0f) { flStat.gPath += st; pLat = gps.lat; pLon = gps.lon; }
      else if (st >= 100.0f) { pLat = gps.lat; pLon = gps.lon; }
    } else { pLat = gps.lat; pLon = gps.lon; pOk = true; }
  }
  // track point for the map sketch
  uint32_t ms = millis();
  if (trkOrigin && (uint32_t)(ms - trkLastMs) >= trkStepMs) {
    trkLastMs = ms;
    float te, tn;
    gpsOffset(trkLat0, trkLon0, gps.lat, gps.lon, te, tn);
    if (te > 32000) te = 32000; if (te < -32000) te = -32000;
    if (tn > 32000) tn = 32000; if (tn < -32000) tn = -32000;
    bool moved = trkN == 0 || fabsf(te - trkX[trkN - 1]) >= 2 || fabsf(tn - trkY[trkN - 1]) >= 2;
    if (moved) {
      if (trkN >= TRK_MAX) {                                  // full: keep every second point, half the rate from now on
        for (int i = 0; i < TRK_MAX / 2; i++) { trkX[i] = trkX[2 * i]; trkY[i] = trkY[2 * i]; }
        trkN = TRK_MAX / 2;
        trkStepMs *= 2;
      }
      trkX[trkN] = (int16_t)lroundf(te);
      trkY[trkN] = (int16_t)lroundf(tn);
      trkN++;
    }
  }
}

// one line of the extra statistics (index 0 .. X_PUMP_LINES-1); nothing for empty track / event slots
static void xPumpLine(Port& p, int i) {
  if (i == 0) {
    // FX,<acc max g>,<at s>,<at local time>,<v rest>,<v load>,<load max>,<v at load max>,<cells>,<link stats seen>,
    //    <LQ min %>,<RSSI min dBm>,<LQ min at local time>,
    //    then per axis R/P/Y: <sustained full stick s>,<mean actual/setpoint> (0 = none)
    float hr[3];
    for (int a = 0; a < 3; a++) hr[a] = flStat.hdS[a] > 0.05f ? flStat.hdSum[a] / flStat.hdS[a] : 0;
    //    since v0.43: <current sensor 0/1>,<mAh armed>,<A max>,<A mean armed>,<mAh since plug-in>,<capacity mAh>,
    //    <remaining % now, -1 = unknown>
    portf(p, "FX,%.2f,%.1f,%lu,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%lu,%.2f,%.3f,%.2f,%.3f,%.2f,%.3f,%d,%.0f,%.1f,%.1f,%.0f,%.0f,%.0f\n", flStat.accMax, flStat.accMaxT,
          (unsigned long)flStat.accMaxEp, flStat.vRest, flStat.vLoad, flStat.loadMax, flStat.vAtLoadMax, batCellCount(), flStat.lsSeen,
          flStat.lqMin, flStat.rssiMin, (unsigned long)flStat.lqMinEp, flStat.hdS[0], hr[0], flStat.hdS[1], hr[1], flStat.hdS[2], hr[2],
          (int)curOn(), flStat.mahArm, flStat.curMax, flStat.curS > 0.5f ? flStat.curAs / flStat.curS : 0.0f, batMah, batCapacity, batRemPct());
  } else if (i == 1) {
    // FG,<module (mode)>,<fix now>,<sats now>,<seen armed>,<sats min>,<sats max>,<home set>,<speed max m/s>,<dist max m>,
    //    <path m>,<height max m>,<track points>,<origin lat>,<origin lon>,<speed max at>,<dist max at>
    portf(p, "FG,%d,%d,%d,%d,%d,%d,%d,%.1f,%.0f,%.0f,%.1f,%d,%ld,%ld,%lu,%lu\n", gps.mode, gps.fix, gps.sats, flStat.gSeen,
          flStat.gSatMin, flStat.gSatMax, (int)trkOrigin, flStat.gSpdMax, flStat.gDistMax, flStat.gPath, flStat.gAltMax, trkN,
          (long)trkLat0, (long)trkLon0, (unsigned long)flStat.gSpdMaxEp, (unsigned long)flStat.gDistMaxEp);
  } else if (i < 2 + TRK_LINES) {
    int i0 = (i - 2) * TRK_PER_LINE;
    if (i0 >= trkN) return;
    char buf[300];
    int n = snprintf(buf, sizeof(buf), "FGT,%d", i0);
    for (int k = i0; k < i0 + TRK_PER_LINE && k < trkN; k++) n += snprintf(buf + n, sizeof(buf) - n, ",%d,%d", trkX[k], trkY[k]);
    portf(p, "%s\n", buf);
  } else {
    int k = i - 2 - TRK_LINES;                                // 0 = oldest stored event
    int n = evTotal < EV_MAX ? evTotal : EV_MAX;
    if (k >= n) return;
    const EvEntry& e = evBuf[(evTotal - n + k) % EV_MAX];
    portf(p, "FE,%lu,%lu,%d,%d,%d\n", (unsigned long)e.ms, (unsigned long)e.ep, e.type, e.a, e.b);
  }
}

// "gps": human-readable status
static void gpsPrint() {
  const char* md[4] = {"searching baud rate", "configuring", "NMEA", "UBX"};
  reply("I,GPS: %s, %s, %lu baud, fix %d, %d satellites\n", gpsEn > 0.5f ? "on" : "off", md[gps.mode & 3],
        (unsigned long)gps.baud, gps.fix, gps.sats);
  if (gps.fix >= 2)
    reply("I,GPS: %.7f %.7f, %.1f m, %.1f m/s, course %.0f, accuracy %.1f m\n", gps.lat * 1e-7, gps.lon * 1e-7, gps.altM,
          gps.spd, gps.crs, gps.hAcc);
  if (homeSet) reply("I,GPS: home set, distance %.0f m, height %.1f m\n", gpsDist, gpsAltRel);
  reply("OK,gps\n");
}

// "gpstest": measures for 3 s without blocking the control loop, then prints a readable diagnosis:
// data on pin 15 at all, readable frames, protocol, update rate, fix and satellites, and whether pin 14 works
// (the module accepted the configuration). Result lines start with "I,GPS-Test:", the end with "OK,gpstest".
const uint32_t GPSTEST_MS = 3000;
static Port*    gtPort = nullptr;
static uint32_t gtStartMs = 0, gtBytes0, gtUbx0, gtUbxE0, gtNmea0, gtNmeaE0;
static uint8_t  gtSatMin, gtSatMax;
static uint32_t gtSolSeen, gtSolN, gtSolFirstMs, gtSolLastMs, gtSatMs0;   // solutions in the test window and their times

static void gpsTestStart() {
  if (gpsEn < 0.5f) { reply("I,GPS test: GPS is off (gps_en = 0). Switch on with \"set gps_en 1\".\nOK,gpstest\n"); return; }
  gtPort = curPort; gtStartMs = millis();
  gtBytes0 = gpsBytes; gtUbx0 = gpsUbxOk; gtUbxE0 = gpsUbxErr; gtNmea0 = gpsNmeaOk; gtNmeaE0 = gpsNmeaErr;
  gtSatMin = 255; gtSatMax = 0;
  gtSolSeen = gps.solutions; gtSolN = 0;
  gtSatMs0 = satInfo.ms;
  if (gps.mode == 3) gpsSatOut(true);                         // satellite list once per second during the test
  reply("I,GPS test running (3 s) ...\n");
}

static void gpsTestPump() {
  if (!gtPort) return;
  if (gps.solutions != gtSolSeen) {                           // new solution: time stamp for the rate
    gtSolSeen = gps.solutions;
    uint32_t ms = millis();
    if (gtSolN++ == 0) gtSolFirstMs = ms;
    gtSolLastMs = ms;
    if (gps.fix > 0) { if (gps.sats < gtSatMin) gtSatMin = gps.sats; if (gps.sats > gtSatMax) gtSatMax = gps.sats; }
  }
  if ((uint32_t)(millis() - gtStartMs) < GPSTEST_MS) return;
  Port& p = *gtPort;
  gtPort = nullptr;
  if (gps.mode == 3) gpsSatOut(false);
  const float sec = GPSTEST_MS / 1000.0f;
  uint32_t by = gpsBytes - gtBytes0, uo = gpsUbxOk - gtUbx0, ue = gpsUbxErr - gtUbxE0;
  uint32_t no = gpsNmeaOk - gtNmea0, ne = gpsNmeaErr - gtNmeaE0;
  const char* md[4] = {"searching baud rate", "configuring", "NMEA", "UBX"};
  // 1) data on pin 15
  if (by == 0) {
    portf(p, "I,GPS test: ERROR - no data on " GPS_RX_TXT ". Check: GPS TX -> " GPS_RX_PIN_TXT ", 5 V and GND, LED on the module.\n");
    portf(p, "I,GPS test: (baud rate search continues, now %lu baud)\nOK,gpstest\n", (unsigned long)gps.baud);
    return;
  }
  portf(p, "I,GPS test: connection ok - %lu bytes/s at %lu baud on " GPS_RX_TXT "\n", (unsigned long)lroundf(by / sec), (unsigned long)gps.baud);
  // 2) readable frames
  if (uo + no == 0) {
    portf(p, "I,GPS test: ERROR - data arrives but is not readable (wrong baud rate or interference). Status: %s.\n", md[gps.mode & 3]);
    portf(p, "I,GPS test: the search tries 115200, 57600, 38400, 9600 baud - repeat the test in a few seconds.\nOK,gpstest\n");
    return;
  }
  portf(p, "I,GPS test: protocol %s - %lu UBX packets, %lu NMEA lines, %lu checksum errors\n", md[gps.mode & 3],
        (unsigned long)uo, (unsigned long)no, (unsigned long)(ue + ne));
  // 3) update rate from the spacing of the solutions (first to last), not from the count in the window
  if (gtSolN == 0) {
    portf(p, "I,GPS test: ERROR - no position data (GGA / NAV-PVT) received. Status: %s.\nOK,gpstest\n", md[gps.mode & 3]);
    return;
  }
  float hz = gtSolN >= 2 && gtSolLastMs > gtSolFirstMs ? (gtSolN - 1) * 1000.0f / (gtSolLastMs - gtSolFirstMs) : 1.0f / sec;
  const char* rate = hz >= 8.0f ? " (10 Hz)" : (hz >= 4.0f ? " (5 Hz)" : (hz >= 0.7f && hz <= 1.5f ? " (1 Hz)" : ""));
  portf(p, "I,GPS test: rate %.1f positions/s%s\n", hz, rate);
  // 4) fix and satellites
  const char* fx[4] = {"no data", "no fix", "2D fix", "3D fix"};
  if (gtSatMax > 0 && gtSatMin != gtSatMax)
    portf(p, "I,GPS test: %s, %d satellites used (%d..%d)", fx[gps.fix & 3], gps.sats, gtSatMin, gtSatMax);
  else
    portf(p, "I,GPS test: %s, %d satellites used", fx[gps.fix & 3], gps.sats);
  if (gps.fix >= 2 && gps.hAcc > 0) portf(p, ", accuracy %.1f m", gps.hAcc);
  portf(p, "\n");
  // satellites received (NAV-SAT, also before the fix): count per system, signal strength
  bool satOk = gps.mode == 3 && satInfo.ms != gtSatMs0;
  if (satOk) {
    const SatInfo& si = satInfo;
    static const char* const GN[7] = {"GPS", "SBAS", "Galileo", "BeiDou", "IMES", "QZSS", "GLONASS"};
    char sys[100] = ""; int sn = 0;
    for (int g = 0; g < 7; g++)
      if (si.gnss[g]) sn += snprintf(sys + sn, sizeof(sys) - sn, "%s%s %d", sn ? ", " : "", GN[g], si.gnss[g]);
    portf(p, "I,GPS test: receiving %d satellites%s%s%s\n", si.vis, sn ? " (" : "", sys, sn ? ")" : "");
    if (si.vis)
      portf(p, "I,GPS test: signal best %d dBHz, mean %d dBHz, %d strong (from 30 dBHz)\n", si.best, si.avg, si.strong);
  } else if (gps.mode == 3) {
    portf(p, "I,GPS test: satellite list not received (module sends no NAV-SAT).\n");
  }
  // assessment
  if (satOk && satInfo.vis == 0)
    portf(p, "I,GPS test: not a single satellite heard - antenna covered (indoors?), upside down or heavily disturbed.\n");
  else if (satOk && satInfo.best < 25)
    portf(p, "I,GPS test: signals very weak - antenna covered or disturbed (ESP32, USB cable, carbon right above it?).\n");
  else if (gps.fix < 3 && satOk && satInfo.strong >= 4)
    portf(p, "I,GPS test: good signals - the fix should come soon (the module is still loading the orbit data, up to about 1 minute).\n");
  else if (gps.fix < 3)
    portf(p, "I,GPS test: no 3D fix yet - clear view of the sky, after power-up it can take 1-2 minutes.\n");
  else if (gps.sats < 6)
    portf(p, "I,GPS test: few satellites - home is set from 5 on, better 8 or more.\n");
  // GPS time and whether the FC clock took it over
  if (gpsUtc && (uint32_t)(millis() - gpsUtcMs) < 5000) {
    char b[24]; fmtTime(b, sizeof(b), gpsUtc + (millis() - gpsUtcMs) / 1000);
    static const char* const TSRC[4] = {"unknown", "configurator", "GPS", "RTC"};
    portf(p, "I,GPS test: GPS time %s UTC - clock of the FC: %s\n", b, TSRC[timeSrc & 3]);
  } else {
    portf(p, "I,GPS test: no valid GPS time yet.\n");
  }
  // 5) pin 14 (TX3): did the module accept the configuration?
  if (gps.mode == 3 && gpsCfgTried)
    portf(p, "I,GPS test: " GPS_TX_TXT " ok - the module accepted the configuration (UBX, 115200 baud).\n");
  else if (gps.mode == 3)
    portf(p, "I,GPS test: " GPS_TX_TXT " not checked - the module already sent UBX (still set from the last start).\n");
  else if (gps.mode == 2)
    portf(p, "I,GPS test: WARNING - configuration without reply, running with NMEA (1 Hz, no climb rate). Check: " GPS_TX_TXT " -> GPS RX.\n");
  else
    portf(p, "I,GPS test: configuration in progress - repeat the test in a few seconds.\n");
  portf(p, "OK,gpstest\n");
}

// =====================================================================
#if WOVFC_TEENSY
// 11d. FIRMWARE UPDATE OVER THE COMMAND LINK (Teensy 4.0)
#else
// 11d. FIRMWARE UPDATE OVER THE COMMAND LINK (ESP32-S3, since v0.40)
#endif
// =====================================================================
#if WOVFC_TEENSY
// The ESP32 (wovFC30_ESP32 or newer) sends a new firmware as Intel HEX file (Arduino IDE: "Sketch > Export
// compiled Binary", file *.TEENSY40.hex). Protocol, one line each:
//   ESP32 -> FC   fwupdate <crc32 hex> <image bytes>     (crc32 and size of the binary image, from the configurator)
//   FC -> ESP32   FX,READY,<free bytes>                  FC is in update mode now (control loop stopped, motors off)
//   ESP32 -> FC   HEX lines (max. FWU_CHUNK_MAX bytes), then "#<n>"   (n = chunk number, from 1)
//   FC -> ESP32   FX,A,<n>              chunk checked and stored, send the next one
#else
// ESP32 #2 (or the configurator over USB) sends the new firmware of this FC. Image = the .bin of this sketch
// (Arduino IDE: "Sketch > Export Compiled Binary", file wovFC43_FC.ino.bin, NOT the .merged.bin), sent as Intel HEX
// records whose addresses are the offsets in the .bin (base 0, like "objcopy -I binary -O ihex"), in ascending order.
// Protocol (unchanged from the Teensy version), one line each:
//   sender -> FC  fwupdate <crc32 hex> <image bytes>     (crc32 and size of the .bin)
//   FC -> sender  FX,READY,<free bytes>                  FC is in update mode now (control loop stopped, motors off)
//   sender -> FC  HEX lines (max. FWU_CHUNK_MAX bytes), then "#<n>"   (n = chunk number, from 1)
//   FC -> sender  FX,A,<n>              chunk checked and stored, send the next one
#endif
//                 FX,E,<n>,<reason>     chunk damaged in transfer (checksum), send it again
#if WOVFC_TEENSY
//   after the end record:  FX,OK,<bytes>,<crc32>  then  FX,MOVE  -> copy, restart (new firmware runs)
#else
//   after the end record:  FX,OK,<bytes>,<crc32>  then  FX,MOVE  -> restart with the new firmware
#endif
//   or                     FX,ABORT,<reason>      -> nothing was changed, the old firmware simply keeps running
#if WOVFC_TEENSY
// The new firmware is first collected in unused flash above the running program (never in the last 64 KB:
// EEPROM parameters and the PJRC restore program). Only when it is complete, the CRC32 and the size match, the image
// starts with the Teensy 4 boot header and contains the identification FWU_ID, it is copied over the old program.
// The copy takes 2-5 s. If the power fails exactly then, the program does not start any more: press the button on
// the Teensy and load the firmware with the Teensy Loader via USB (always possible). Parameters are kept.
// Flash access uses the routines of the Teensy core (eeprom.c, run from RAM), like FlasherX by Joe Pasquariello.

#ifndef FWU_FLASH_BASE
extern "C" {
  void eepromemu_flash_write(void* addr, const void* data, uint32_t len);
  void eepromemu_flash_erase_sector(void* addr);
  extern unsigned long _flashimagelen;            // size of the running program in flash (linker symbol)
}
#define FWU_FLASH_BASE  0x60000000UL
#define FWU_IMAGE_LEN   ((uint32_t)&_flashimagelen)
#define FWU_PTR(a)      ((const volatile uint32_t*)(uintptr_t)(a))
#define FWU_REBOOT()    do { (*(volatile uint32_t*)0xE000ED0C) = 0x05FA0004UL; while (1) {} } while (0)
// all interrupts off for good: NVIC disable registers (all IRQs) and SysTick (the flash routines of the core
// switch the global interrupt flag back on after each call)
#define FWU_IRQ_OFF()   do { __disable_irq(); \
                             for (int i_ = 0; i_ < 8; i_++) ((volatile uint32_t*)0xE000E180UL)[i_] = 0xFFFFFFFFUL; \
                             (*(volatile uint32_t*)0xE000E010UL) = 0; } while (0)
#endif
#else
// The image goes into the second OTA partition (Update library) while the old firmware keeps running. Only when it
// is complete, the CRC32 and the size match, it is an ESP32 image (0xE9) with the identification FWU_ID and the ESP32
// image check passes, the boot partition is switched and the ESP32 restarts. A power failure during the update
// changes nothing. Parameters (EEPROM in NVS) are kept.
#endif

#if WOVFC_TEENSY
const uint32_t FWU_FLASH_TOP = FWU_FLASH_BASE + 0x1F0000UL;   // Teensy 4.0: 2 MB flash, last 64 KB reserved
const uint32_t FWU_SECTOR    = 4096;
const int      FWU_CHUNK_MAX = 1600;                          // bytes of HEX text per chunk (ESP32 sends less)
#else
const int      FWU_CHUNK_MAX = 1600;                          // bytes of HEX text per chunk (the sender sends less)
#endif
const uint32_t FWU_TIMEOUT_MS = 20000;                        // no data for this long: abort
#if WOVFC_TEENSY
// Identification: only a firmware containing this text is accepted (every wovFC from v0.30 on contains it,
// because this code uses it). Protects against loading another program or a Teensy 4.1 build by mistake.
#if defined(ARDUINO_TEENSY41)
static const char FWU_ID[] = "wovFC-FW-T41";                  // a Teensy 4.1 build is never accepted by a Teensy 4.0
#else
static const char FWU_ID[] = "wovFC-FW-T40";
#endif
#else
// Identification: only a firmware containing this text is accepted (it is in every wovFC for ESP32 #1 from v0.40
// on, because this code uses it). Protects against loading the firmware of ESP32 #2 or another program by mistake.
static const char FWU_ID[] = "wovFC-FW-S3FC";
#endif

#if WOVFC_TEENSY
static uint32_t fwuBuf = 0;                  // flash address of the buffer (above the running program)
static uint32_t fwuCap = 0;                  // size of the buffer in bytes
static uint32_t fwuSec[FWU_SECTOR / 4];      // RAM copy of the sector being filled
static int32_t  fwuSecNo = -1;
static uint8_t  fwuDone[64];                 // bit per buffer sector: already written to flash
static uint32_t fwuEnd = 0;                  // highest image offset written + 1
static uint32_t fwuSeg = 0;                  // address base from record types 02/04
#endif
static char     fwuChunk[FWU_CHUNK_MAX + 100];
#if WOVFC_TEENSY

static uint32_t fwuRead32(uint32_t addr) { return *FWU_PTR(addr); }
static bool fwuIsDone(int32_t s) { return (fwuDone[s >> 3] >> (s & 7)) & 1; }

// Writes the RAM sector into the buffer sector in flash (erase, then program word by word, 0xFFFFFFFF skipped)
static void fwuFlush() {
  if (fwuSecNo < 0) return;
  uint32_t a = fwuBuf + (uint32_t)fwuSecNo * FWU_SECTOR;
  eepromemu_flash_erase_sector((void*)(uintptr_t)a);
  for (uint32_t i = 0; i < FWU_SECTOR / 4; i++) {
    uint32_t w = fwuSec[i];
    if (w != 0xFFFFFFFFUL) eepromemu_flash_write((void*)(uintptr_t)(a + 4 * i), &w, 4);
  }
  fwuDone[fwuSecNo >> 3] |= (uint8_t)(1u << (fwuSecNo & 7));
}

static void fwuSelect(int32_t s) {
  if (s == fwuSecNo) return;
  fwuFlush();
  fwuSecNo = s;
  uint32_t a = fwuBuf + (uint32_t)s * FWU_SECTOR;
  for (uint32_t i = 0; i < FWU_SECTOR / 4; i++) fwuSec[i] = fwuIsDone(s) ? fwuRead32(a + 4 * i) : 0xFFFFFFFFUL;
}

static void fwuPut(uint32_t off, const uint8_t* d, int n) {
  for (int i = 0; i < n; i++, off++) {
    fwuSelect((int32_t)(off / FWU_SECTOR));
    ((uint8_t*)fwuSec)[off % FWU_SECTOR] = d[i];
  }
  if (off > fwuEnd) fwuEnd = off;
}

static uint8_t fwuImageByte(uint32_t off) {
  uint32_t w = fwuRead32(fwuBuf + (off & ~3UL));
  return (uint8_t)(w >> (8 * (off & 3)));
}
#else
static uint32_t fwuEnd = 0;                  // bytes written so far (= next expected offset)
static uint32_t fwuSeg = 0;                  // address base from record types 02/04
#endif

static uint32_t crc32Update(uint32_t c, uint8_t b) {
  c ^= b;
  for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320UL & (0UL - (c & 1)));
  return c;
}

static int hexNib(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// One Intel HEX record -> bytes (count, addr hi, addr lo, type, data..., checksum). false = damaged.
static bool fwuDecode(const char* l, int n, uint8_t* rec, int& recLen) {
  if (n < 11 || l[0] != ':' || ((n - 1) & 1)) return false;
  recLen = (n - 1) / 2;
  if (recLen > 64) return false;
  uint8_t sum = 0;
  for (int i = 0; i < recLen; i++) {
    int hi = hexNib(l[1 + 2 * i]), lo = hexNib(l[2 + 2 * i]);
    if (hi < 0 || lo < 0) return false;
    rec[i] = (uint8_t)(hi * 16 + lo);
    sum += rec[i];
  }
  return sum == 0 && recLen == rec[0] + 5;
}

#if WOVFC_TEENSY
// Copies the new program from the buffer to the start of flash and restarts. Runs from RAM (ITCM) with all
// interrupts off: from here on nothing may run from flash.
FASTRUN static void fwuMove(uint32_t len) {
  FWU_IRQ_OFF();
  for (uint32_t off = 0; off < len; off += FWU_SECTOR) {
    eepromemu_flash_erase_sector((void*)(uintptr_t)(FWU_FLASH_BASE + off));
    for (uint32_t i = 0; i < FWU_SECTOR && off + i < len; i += 4) {
      uint32_t w = *FWU_PTR(fwuBuf + off + i);                  // read first (into RAM), then program
      if (w != 0xFFFFFFFFUL) eepromemu_flash_write((void*)(uintptr_t)(FWU_FLASH_BASE + off + i), &w, 4);
    }
  }
  FWU_REBOOT();
}

// Reads one line; returns length, -1 = timeout, -2 = too long
#else
// Reads one line; returns length, -1 = timeout, -2 = too long. Keeps the SPI link running while waiting.
#endif
static int fwuReadLine(Stream* io, char* b, int cap) {
  int n = 0;
  uint32_t t0 = millis();
  for (;;) {
    if (!io->available()) {
      if ((uint32_t)(millis() - t0) > FWU_TIMEOUT_MS) return -1;
#if !WOVFC_TEENSY
      linkService();
#endif
      continue;
    }
    int c = io->read();
    t0 = millis();
    if (c == '\r') continue;
    if (c == '\n') { b[n] = '\0'; return n; }
    if (n >= cap - 1) return -2;
    b[n++] = (char)c;
  }
}

#if WOVFC_TEENSY
// Update mode. Returns only on abort (old firmware keeps running); on success the Teensy restarts.
#else
// Update mode. Returns only on abort (old firmware keeps running); on success the ESP32 restarts.
#endif
static void fwUpdateRun(Port& p, uint32_t crcExpected, uint32_t lenExpected) {
#if WOVFC_TEENSY
  fwuBuf = (FWU_FLASH_BASE + FWU_IMAGE_LEN + 2 * FWU_SECTOR - 1) & ~(FWU_SECTOR - 1);   // one sector of margin
  fwuCap = fwuBuf < FWU_FLASH_TOP ? FWU_FLASH_TOP - fwuBuf : 0;
  if (lenExpected < 8192 || lenExpected > fwuCap) {
    portf(p, "FX,ABORT,size %lu does not fit (free %lu)\n", (unsigned long)lenExpected, (unsigned long)fwuCap);
    return;
  }
#else
  const uint32_t cap = (uint32_t)ESP.getFreeSketchSpace();   // size of the other OTA partition
  if (lenExpected < 8192 || lenExpected > cap) {
    portf(p, "FX,ABORT,size %lu does not fit (free %lu)\n", (unsigned long)lenExpected, (unsigned long)cap);
    return;
  }
#endif
#if WOVFC_TEENSY
  memset(fwuDone, 0, sizeof(fwuDone));
  fwuSecNo = -1;
#endif
  fwuEnd = 0;
  fwuSeg = 0;
  mtestMotor = 0;
  stestServo = 0;
  for (int i = 0; i < 4; i++) { motorCmd[i] = 0.0f; servoCmd[i] = 0.0f; }
  motorCmd[4] = 0.0f;
  motorsOutput();                                        // motors stopped, servos centred
  servosOutput();
#if !WOVFC_TEENSY
  if (!Update.begin(lenExpected)) {
    portf(p, "FX,ABORT,Update.begin: %s\n", Update.errorString());
    return;
  }
#endif
  logAll("I,Firmware update: receiving (FC functions paused)\n");
#if WOVFC_TEENSY
  portf(p, "FX,READY,%lu\n", (unsigned long)fwuCap);
#else
  portf(p, "FX,READY,%lu\n", (unsigned long)cap);
#endif
  const char* why = nullptr;
  int32_t lastSeq = 0;
  int chunkLen = 0;
  bool eof = false;
  char line[80];
  uint8_t rec[64];
  int recLen = 0;
#if !WOVFC_TEENSY
  uint32_t crc = 0xFFFFFFFFUL;
  uint8_t firstByte = 0;
  const int idLen = (int)strlen(FWU_ID);
  int idPos = 0;
  bool idFound = false;
#endif
  while (!why) {
    int n = fwuReadLine(p.io, line, sizeof(line));
    if (n == -1) { why = "timeout"; break; }
    if (n == -2) { chunkLen = 0; continue; }             // garbage: the chunk check will fail and be repeated
    if (n == 0) continue;
    if (strcmp(line, "abort") == 0) { why = "aborted"; break; }
    if (line[0] == ':') {
      if (chunkLen + n + 1 < (int)sizeof(fwuChunk)) { memcpy(fwuChunk + chunkLen, line, n); chunkLen += n; fwuChunk[chunkLen++] = '\n'; }
      else chunkLen = (int)sizeof(fwuChunk);             // too much: rejected below
      continue;
    }
    if (line[0] != '#') continue;                        // anything else is ignored
    int32_t seq = atol(line + 1);
    if (seq == lastSeq && seq > 0) { portf(p, "FX,A,%ld\n", (long)seq); chunkLen = 0; continue; }   // ack was lost
    if (seq != lastSeq + 1) { why = "sequence"; break; }
    // 1st pass: everything intact?
    bool ok = chunkLen < (int)sizeof(fwuChunk);
    for (int a = 0; ok && a < chunkLen;) {
      int b = a;
      while (b < chunkLen && fwuChunk[b] != '\n') b++;
      ok = fwuDecode(fwuChunk + a, b - a, rec, recLen);
      a = b + 1;
    }
    if (!ok) { portf(p, "FX,E,%ld,checksum\n", (long)seq); chunkLen = 0; continue; }
#if WOVFC_TEENSY
    // 2nd pass: store
#else
    // 2nd pass: write (the records must come in ascending order without gaps)
#endif
    for (int a = 0; a < chunkLen && !why && !eof;) {
      int b = a;
      while (b < chunkLen && fwuChunk[b] != '\n') b++;
      fwuDecode(fwuChunk + a, b - a, rec, recLen);
      a = b + 1;
      uint8_t type = rec[3];
      if (type == 0x00) {
        uint32_t addr = fwuSeg + ((uint32_t)rec[1] << 8 | rec[2]);
#if WOVFC_TEENSY
        if (addr < FWU_FLASH_BASE || addr + rec[0] > FWU_FLASH_TOP) { why = "address outside the program memory"; break; }
        uint32_t off = addr - FWU_FLASH_BASE;
        if (off + rec[0] > fwuCap) { why = "firmware too large"; break; }
        fwuPut(off, rec + 4, rec[0]);
#else
        uint32_t cnt = rec[0];
        if (addr != fwuEnd) { why = "gap or wrong order in the HEX file (base address 0 expected)"; break; }
        if (addr + cnt > lenExpected) { why = "firmware larger than announced"; break; }
        if (cnt == 0) continue;
        if (Update.write(rec + 4, cnt) != cnt) { why = Update.errorString(); break; }
        for (uint32_t i = 0; i < cnt; i++) {
          uint8_t c = rec[4 + i];
          if (fwuEnd + i == 0) firstByte = c;
          crc = crc32Update(crc, c);
          if (!idFound) {                                // search the identification text in the stream
            if (c == (uint8_t)FWU_ID[idPos]) { if (++idPos == idLen) idFound = true; }
            else idPos = (c == (uint8_t)FWU_ID[0]) ? 1 : 0;
          }
        }
        fwuEnd += cnt;
#endif
      } else if (type == 0x01) {
        eof = true;
      } else if (type == 0x02) {
        fwuSeg = ((uint32_t)rec[4] << 8 | rec[5]) << 4;
      } else if (type == 0x04) {
        fwuSeg = ((uint32_t)rec[4] << 8 | rec[5]) << 16;
      } else if (type != 0x03 && type != 0x05) {
        why = "unknown record type";
      }
    }
    if (why) break;
    lastSeq = seq;
    chunkLen = 0;
    statusLed(seq & 1);
    if (!eof) { portf(p, "FX,A,%ld\n", (long)seq); continue; }
#if WOVFC_TEENSY
    // end record: write the last sector, fill gaps, check everything
    fwuFlush();
    for (int32_t s = 0; s < (int32_t)((fwuEnd + FWU_SECTOR - 1) / FWU_SECTOR); s++) {
      if (!fwuIsDone(s)) { fwuSelect(s); fwuFlush(); fwuSecNo = -1; }
    }
    fwuSecNo = -1;
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < fwuEnd; i++) crc = crc32Update(crc, fwuImageByte(i));
#else
    // end record: check everything, then switch the boot partition
#endif
    crc = ~crc;
#if WOVFC_TEENSY
    bool idFound = false;
    int idLen = (int)strlen(FWU_ID);
    for (uint32_t i = 0; !idFound && i + idLen <= fwuEnd; i++) {
      int k = 0;
      while (k < idLen && fwuImageByte(i + k) == (uint8_t)FWU_ID[k]) k++;
      idFound = (k == idLen);
    }
#endif
    if (fwuEnd != lenExpected) why = "size does not match";
    else if (crc != crcExpected) why = "CRC32 does not match";
#if WOVFC_TEENSY
    else if (fwuRead32(fwuBuf) != 0x42464346UL || fwuImageByte(0x1000) != 0xD1) why = "not a Teensy 4 program";
    else if (!idFound) why = "no wovFC firmware for Teensy 4.0";
#else
    else if (firstByte != 0xE9) why = "not an ESP32 program (use .bin, not .merged.bin)";
    else if (!idFound) why = "no wovFC firmware for ESP32 #1 (flight control)";
    else if (!Update.end()) why = Update.errorString();          // ESP32 image check, then boot partition
#endif
    if (why) break;
    portf(p, "FX,OK,%lu,%08lX\n", (unsigned long)fwuEnd, (unsigned long)crc);
    portf(p, "FX,MOVE\n");
#if WOVFC_TEENSY
    if (&p != &ports[0]) portf(ports[0], "I,Firmware update: new firmware checked, copying, restart ...\n");
    p.io->flush();
#else
    if (&p != &ports[0]) portf(ports[0], "I,Firmware update: new firmware checked, restart ...\n");
    uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < 200) { linkService(); delay(1); }   // let the last lines go out
#endif
    Serial.flush();
#if WOVFC_TEENSY
    delay(50);
    fwuMove(fwuEnd);                                     // does not return
#else
    ESP.restart();                                       // does not return
#endif
  }
#if !WOVFC_TEENSY
  Update.abort();
#endif
  portf(p, "FX,ABORT,%s\n", why);
  logAll("I,Firmware update aborted (%s), old firmware keeps running\n", why);
  statusLed(false);
}

static void printHelp() {
  reply("I,Commands: help | ver | dump | pdump | get <name> | set <name> <value> | save | load | defaults\n");
  reply("I,         set name_drone <text>  (name of the aircraft, max. 12 characters, empty = no name)\n");
  reply("I,         calib | level | level reset | imuacc | stream <0|1|2> | status | mtest <1-4> <0-30 percent>\n");
  reply("I,         curcal  (zero point of the current sensor: battery in, motors off; stores cur_offset)\n");
  reply("I,         stest <1-4> <-100..100 percent>  (servo test, disarmed only, runs for 1 s, then centre)\n");
  reply("I,         esccal start [s] | low | stop | boot [s] | bootcancel  (ESC throttle calibration, PWM/OneShot125 only, WITHOUT propellers)\n");
  reply("I,         stats | stats reset | statsraw  (flight statistics incl. spectrum and step response since power-up)\n");
  reply("I,         looptime [bench]  (control loop time of the last second; bench: parts measured in the cache)\n");
  reply("I,         While armed the configurator is locked: commands -> ERR, no stream, output paused until disarm\n");
  reply("I,         time  (show the time; the configurator sets it when connecting)\n");
  reply("I,         lang <0|1>  (language of the configurator and the flight report: 0 German, 1 English; stores only this value)\n");
  reply("I,         gps  (GPS status) | gpstest  (3 s test: connection, protocol, 1 Hz / 10 Hz, satellites, " GPS_PINS_TXT ")\n");
  reply("I,         osddemo <0|1>  (OSD demo: all elements with simulated values, only the attitude from the IMU; disarmed only)\n");
  reply("I,         osdstats [0]  (show the flight statistics in the OSD for 30 s; also comes automatically after disarm)\n");
  reply("I,         mixinfo  (all mixer tables: X,<layout>,<name>,<bi> and XO,<layout>,<output>,<pin>,<thr>,<roll>,<pitch>,<yaw>,<text>)\n");
  reply("I,                  (forward flight tables VTOL: XF,<type>,<name>,<bi>,<tiltmask> and XFO,... like XO)\n");
  reply("I,set, save, load, defaults, calib, level, mtest only when not armed.\n");
}

static void printLoopTime();   // loop time bench, defined before loop()
static void loopBench();       // "looptime bench": the same code in a tight loop (code stays in the cache)

static void handleCommand(char* line) {
  char raw[100];                                    // unsplit copy (the name may contain spaces)
  strncpy(raw, line, sizeof(raw) - 1);
  raw[sizeof(raw) - 1] = '\0';
  char* sv;
  char* cmd = strtok_r(line, " \t", &sv);
  if (cmd == nullptr) return;
  char* a1 = strtok_r(nullptr, " \t", &sv);
  char* a2 = strtok_r(nullptr, " \t", &sv);

  if (strcmp(cmd, "help") == 0) {
    printHelp();
  } else if (strcmp(cmd, "ver") == 0) {
    reply("I,%s, %d parameters, " HW_NAME "\n", FW_VERSION, PARAM_COUNT);   // hardware since v0.41 (configurator)
  } else if (strcmp(cmd, "dump") == 0) {
    for (int i = 0; i < PARAM_COUNT; i++) reply("%s = %.6g\n", PARAMS[i].name, *PARAMS[i].ptr);
    reply("name_drone = %s\n", droneName);
    reply("OK,dump,%d\n", PARAM_COUNT);
  } else if (strcmp(cmd, "stats") == 0) {
    if (a1 != nullptr && strcmp(a1, "reset") == 0) {
      statsReset();
      reply("OK,statsreset\n");
    } else {
      printStats();
    }
  } else if (strcmp(cmd, "statsraw") == 0) {
    printStatsRaw();
  } else if (strcmp(cmd, "mixinfo") == 0) {
    curPort->mixPending = mixInfoLines();                    // sent in portions by mixPump()
  } else if (strcmp(cmd, "pdump") == 0) {
    curPort->paramPending = PARAM_COUNT + 2;                 // sent in portions by paramPump() (+ name + terminator)
  } else if (strcmp(cmd, "get") == 0 && a1 && strcmp(a1, "name_drone") == 0) {
    reply("N,name_drone,%s\n", droneName);
  } else if (strcmp(cmd, "get") == 0) {
    const Param* p = a1 ? findParam(a1) : nullptr;
    if (p) printParam(*p);
    else reply("ERR,unknown parameter\n");
  } else if (strcmp(cmd, "status") == 0) {
    printStatusHuman(*curPort);
  } else if (strcmp(cmd, "looptime") == 0) {
    if (a1 && strcmp(a1, "bench") == 0) loopBench();
    else printLoopTime();
  } else if (strcmp(cmd, "gps") == 0) {
    gpsPrint();
  } else if (strcmp(cmd, "gpstest") == 0) {
    gpsTestStart();
  } else if (strcmp(cmd, "osddemo") == 0) {                // since v0.39: OSD demo with simulated values
    bool on = a1 ? atoi(a1) != 0 : !osdDemo;
    if (on && !osdOn) { reply("ERR,OSD is off (osd_en = 0)\n"); return; }
    if (on && armed) { reply("ERR,OSD demo only when disarmed\n"); return; }
    if (on && !osdDemo) osdDemoT0 = millis();
    osdDemo = on;
    reply("OK,osddemo,%d\n", on ? 1 : 0);
  } else if (strcmp(cmd, "osdstats") == 0) {               // since v0.39: flight statistics page on the OSD (30 s)
    bool on = a1 ? atoi(a1) != 0 : true;
    if (on && !osdOn) { reply("ERR,OSD is off (osd_en = 0)\n"); return; }
    if (on && armed) { reply("ERR,statistics page only when disarmed\n"); return; }
    osdStatsT0 = on ? (millis() | 1) : 0;
    osdStatsDemo = osdDemo || flStat.armCount == 0;           // no flight yet / demo: simulated values
    reply("OK,osdstats,%d,%d\n", on ? 1 : 0, osdStatsDemo ? 1 : 0);
  } else if (strcmp(cmd, "stream") == 0) {
    int m = a1 ? atoi(a1) : 0;
    if (m < 0 || m > 2) m = 0;
    curPort->streamMode = (uint8_t)m;
    reply("OK,stream,%d\n", m);
  } else if (strcmp(cmd, "time") == 0) {
    if (a1) {                                            // set: time <UTC seconds> <offset to UTC in minutes>
      char* end = nullptr;
      unsigned long utc = strtoul(a1, &end, 10);
      long tz = a2 ? atol(a2) : 0;
      if (end == a1 || *end != '\0' || utc < 1704067200UL || utc > 4102444800UL || tz < -840 || tz > 840) {
        reply("ERR,time <UTC seconds> <offset to UTC in minutes>\n");
        return;
      }
      rtc_set(utc + tz * 60L);
      tzMin = (int32_t)tz;
      timeSynced = true;
      timeSrc = 1;
      timeSendEsp();
      logDateMsg();
    }
    uint32_t t = timeNow();
    char b[24] = "unknown";
    if (t) fmtTime(b, sizeof(b), t);
    static const char* const TSRC[4] = {"unknown", "configurator", "GPS", "RTC"};
    reply("OK,time,%lu,%ld,%s,%s\n", (unsigned long)t, (long)tzMin, b, TSRC[timeSrc & 3]);
  } else if (armed) {
    reply("ERR,not possible while armed\n");
  } else if (strcmp(cmd, "set") == 0 && a1 && strcmp(a1, "name_drone") == 0) {
    // text after "name_drone" from the unsplit line, leading/trailing spaces removed
    char* t = strstr(raw, "name_drone") + 10;
    while (*t == ' ' || *t == '\t') t++;
    int n = (int)strlen(t);
    while (n > 0 && (t[n - 1] == ' ' || t[n - 1] == '\t')) t[--n] = '\0';
    if (!nameValid(t)) { reply("ERR,name: max. 12 characters, no comma\n"); return; }
    memcpy(droneName, t, n + 1);
    reply("OK,set,name_drone,%s\n", droneName);
  } else if (strcmp(cmd, "set") == 0) {
    const Param* p = a1 ? findParam(a1) : nullptr;
    if (!p) { reply("ERR,unknown parameter\n"); return; }
    if (!a2) { reply("ERR,value missing\n"); return; }
    char* end = nullptr;
    float v = strtof(a2, &end);
    if (end == a2 || *end != '\0' || !(v >= p->mn && v <= p->mx)) {
      reply("ERR,value invalid or outside %.6g .. %.6g\n", p->mn, p->mx);
      return;
    }
    *p->ptr = v;
    applyParamHooks(p->hook);
    reply("OK,set,%s,%.6g\n", p->name, *p->ptr);
    if (strstr(p->name, "_ch")) {                  // two switches on one channel (v0.38)
      const char* c = chanClash();
      if (c) reply("I,Caution: %s - two switches on the same channel\n", c);
    }
  } else if (strcmp(cmd, "lang") == 0) {
    // language of configurator and flight report, stored on its own (see paramsSaveOne)
    if (!a1 || (strcmp(a1, "0") != 0 && strcmp(a1, "1") != 0)) { reply("ERR,lang 0 (German) or 1 (English)\n"); return; }
    langSel = (float)atoi(a1);
    paramsSaveOne(findParam("lang"));
    reply("OK,lang,%d\n", (int)langSel);
  } else if (strcmp(cmd, "save") == 0) {
    paramsSave();
    nameSave();
    reply("OK,save\n");
  } else if (strcmp(cmd, "load") == 0) {
    if (paramsLoad()) {
      if (!nameLoad()) droneName[0] = '\0';
      applyAllHooks();
      reply("OK,load\n");
    } else {
      reply("ERR,EEPROM empty or invalid\n");
    }
  } else if (strcmp(cmd, "defaults") == 0) {
    paramsDefaults();
    applyAllHooks();
    reply("OK,defaults\n");
  } else if (strcmp(cmd, "level") == 0) {
    if (a1 != nullptr && strcmp(a1, "reset") == 0) {
      trimRoll = 0.0f;
      trimPitch = 0.0f;
      updateMount();
      if (calibOK) initAttitudeFromAcc();
      reply("OK,level,0,0\n");
    } else if (!calibOK) {
      reply("ERR,IMU not calibrated\n");
    } else {
      reply("I,Level calibration: hold the vehicle still in its target attitude ...\n");
      float lr = 0.0f, lp = 0.0f;
      int res = levelCalibrate(&lr, &lp);
      if (res == 0) {
        trimRoll = lr;
        trimPitch = lp;
        updateMount();
        initAttitudeFromAcc();
        reply("OK,level,%.3f,%.3f\n", trimRoll, trimPitch);
      } else if (res == 2) {
        reply("ERR,movement detected, hold the vehicle still\n");
      } else if (res == 3) {
        reply("ERR,deviation above 30 deg: check imu_pitch/imu_roll\n");
      } else {
        reply("ERR,sensor does not answer\n");
      }
    }
  } else if (strcmp(cmd, "curcal") == 0) {
    // since v0.43: zero point of the current sensor (battery in, motors off). Stores only cur_offset.
    if (!curOn()) { reply("ERR,current sensor off (cur_en = 0)\n"); return; }
    float sum = 0.0f;
    for (int i = 0; i < 50; i++) { sum += curReadMv(); delay(4); motorsKeepAlive(); linkService(); }
    float mv = sum / 50.0f;
    if (mv < 50.0f || mv > 2500.0f) { reply("ERR,sensor output %.0f mV: check the wiring\n", mv); return; }
    curOffset = mv;
    curA = 0.0f;
    paramsSaveOne(findParam("cur_offset"));
    reply("OK,curcal,%.0f\n", mv);
  } else if (strcmp(cmd, "imuacc") == 0) {
    // since v0.43: averaged acceleration in the sensor frame for the automatic mounting detection of the
    // configurator (two attitudes -> imu_roll/imu_pitch/imu_yaw). Reply: OK,imuacc,<ax>,<ay>,<az> in g
    float am[3];
    int res = measureStillAcc(am);
    if (res == 0) reply("OK,imuacc,%.4f,%.4f,%.4f\n", am[0], am[1], am[2]);
    else if (res == 2) reply("ERR,movement detected, hold the vehicle still\n");
    else reply("ERR,sensor does not answer\n");
  } else if (strcmp(cmd, "calib") == 0) {
    reply("I,Calibration running, hold the vehicle still ...\n");
    calibOK = calibrateImu();
    if (calibOK) reply("OK,calib\n");
    else reply("ERR,calibration failed\n");
  } else if (strcmp(cmd, "esccal") == 0) {
    escCalCommand(a1, a2);
  } else if (strcmp(cmd, "mtest") == 0) {
    if (rc[CH_ARM] > ARM_SWITCH_US) { reply("ERR,switch the arm switch off first\n"); return; }
    if (escCalState == 1) { reply("ERR,ESC calibration running\n"); return; }
    int n = a1 ? atoi(a1) : 0;
    float pct = a2 ? (float)atof(a2) : 0.0f;
    if (n == 5 && !m5Used) { reply("ERR,M5 only with Airplane (quad VTOL) as forward flight type\n"); return; }
    if (n < 0 || n > 5 || !(pct >= 0.0f && pct <= 30.0f)) { reply("ERR,mtest <1-5> <0-30>\n"); return; }
    if (n == 0 || pct <= 0.0f) {
      mtestMotor = 0;
    } else {
      mtestMotor = n;
      mtestLevel = pct / 100.0f;
      mtestUntil = millis() + 1000;          // must be renewed at least every second
    }
    reply("OK,mtest,%d\n", mtestMotor);
  } else if (strcmp(cmd, "stest") == 0) {
    if (rc[CH_ARM] > ARM_SWITCH_US) { reply("ERR,switch the arm switch off first\n"); return; }
    int n = a1 ? atoi(a1) : 0;
    float pct = a2 ? (float)atof(a2) : 0.0f;
    if (n < 0 || n > 4 || !(pct >= -100.0f && pct <= 100.0f)) { reply("ERR,stest <1-4> <-100..100>\n"); return; }
    if (n == 0) {
      stestServo = 0;
    } else {
      stestServo = n;
      stestLevel = pct / 100.0f;
      stestUntil = millis() + 1000;            // must be renewed at least every second
    }
    reply("OK,stest,%d\n", stestServo);
  } else if (strcmp(cmd, "fwupdate") == 0) {
    if (rc[CH_ARM] > ARM_SWITCH_US) { reply("ERR,switch the arm switch off first\n"); return; }
    if (escCalState == 1) { reply("ERR,ESC calibration running\n"); return; }
    uint32_t crc = a1 ? (uint32_t)strtoul(a1, nullptr, 16) : 0;
    uint32_t len = a2 ? (uint32_t)strtoul(a2, nullptr, 10) : 0;
    fwUpdateRun(*curPort, crc, len);                     // returns only on abort
  } else {
    reply("ERR,unknown command (help)\n");
  }
}

static void serialPoll() {
  for (int i = 0; i < 2; i++) {
    Port& p = ports[i];
    int guard = armed ? 64 : 256;                 // limited per pass, the flight loop has priority
    while (guard-- > 0 && p.io->available()) {
      char c = (char)p.io->read();
      if (c == '\r') continue;
      if (c == '\n') {
        p.buf[p.len] = '\0';
        if (p.len > 0) {
          curPort = &p;
          if (armed) portf(p, "ERR,armed - configurator locked in flight\n");   // configurator off while armed
          else handleCommand(p.buf);
        }
        p.len = 0;
      } else if (p.len < (int)sizeof(p.buf) - 1) {
        p.buf[p.len++] = c;
      } else {
        p.len = 0;                                // line too long: discard
      }
    }
  }
}

// =====================================================================
// 11b. FLIGHT LOG (ArduPilot DataFlash format, binary, to the bridge: Teensy Serial4, ESP32 #1 over the SPI link)
// =====================================================================
// Each record: 0xA3 0x95 <type> <fields ...> (little endian). The FMT records at the start describe all types,
// so log viewers can read the file without knowing wovFC. The ESP32 opens a new file when data starts
// arriving and closes it after 0.5 s without data.

struct LogFmt { uint8_t id; const char* name; const char* fmt; const char* cols; };
enum { LOG_FMT = 128, LOG_PARM, LOG_MSG, LOG_ATT, LOG_RATE, LOG_PIDR, LOG_PIDP, LOG_PIDY, LOG_IMU, LOG_RCIN, LOG_RCOU, LOG_STAT, LOG_NTCH, LOG_TRAN,
       LOG_FWPR, LOG_FWPP, LOG_FWPY, LOG_BAT, LOG_GPS, LOG_RSSI, LOG_MODE, LOG_EV };
static const LogFmt LOG_FMTS[] = {
  {LOG_FMT,  "FMT",  "BBnNZ",      "Type,Length,Name,Format,Columns"},
  {LOG_PARM, "PARM", "QNf",        "TimeUS,Name,Value"},
  {LOG_MSG,  "MSG",  "QZ",         "TimeUS,Message"},
  {LOG_ATT,  "ATT",  "Qfff",       "TimeUS,Roll,Pitch,Yaw"},
  {LOG_RATE, "RATE", "Qfffffffff", "TimeUS,RDes,R,ROut,PDes,P,POut,YDes,Y,YOut"},
  {LOG_PIDR, "PIDR", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_PIDP, "PIDP", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_PIDY, "PIDY", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_IMU,  "IMU",  "Qffffff",    "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ"},
  {LOG_RCIN, "RCIN", "QHHHHHH",    "TimeUS,C1,C2,C3,C4,C5,C6"},
  {LOG_RCOU, "RCOU", "Qfffffffff", "TimeUS,M1,M2,M3,M4,S1,S2,S3,S4,M5"},   // M5 since v0.37
  {LOG_STAT, "STAT", "QBBBfHI",    "TimeUS,Armed,Mode,Link,Thr,LoopUs,Drops"},
  {LOG_NTCH, "NTCH", "Qfff",       "TimeUS,NX,NY,NZ"},
  {LOG_TRAN, "TRAN", "Qfffffff",   "TimeUS,Cmd,Pos,Ang,BPitch,DesR,DesP,DesY"},
  {LOG_FWPR, "FWPR", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_FWPP, "FWPP", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_FWPY, "FWPY", "Qfffffff",   "TimeUS,Tar,Act,Err,P,I,D,FF"},
  {LOG_BAT,  "BAT",  "QBffffff",   "TimeUS,Inst,Volt,VoltCell,Cells,Curr,CurrTot,RemPct"},   // Curr.. since v0.43 (as ArduPilot)
  // same layout as ArduPilot (GMS/GWk = GPS time, HDop x100, Alt in cm, VZ down positive): UAV Log Viewer and
  // Mission Planner need GMS and GWk, with the own layout up to v0.33 plot.ardupilot.org stayed empty
  {LOG_GPS,  "GPS",  "QBIHBcLLefffB", "TimeUS,Status,GMS,GWk,NSats,HDop,Lat,Lng,Alt,Spd,GCrs,VZ,U"},
  // MODE and EV as in ArduPilot: the UAV Log Viewer colours the trajectory by flight mode and draws nothing
  // without MODE messages. ModeNum like ArduCopter: 0 = STABILIZE (= ANGLE), 1 = ACRO (= RATE). EV: 10 armed, 11 disarmed.
  {LOG_MODE, "MODE", "QMBB",       "TimeUS,Mode,ModeNum,Rsn"},
  {LOG_EV,   "EV",   "QB",         "TimeUS,Id"},
  {LOG_RSSI, "RSSI", "Qff",        "TimeUS,RXRSSI,RXLQ"},
};
const int LOG_FMT_COUNT = sizeof(LOG_FMTS) / sizeof(LOG_FMTS[0]);

static uint8_t  logTxBuf[8192];
static bool     logActive = false;
static int      logParamNext = -1;         // >= 0: PARM records still to be sent
static uint32_t logDrops = 0;              // records dropped because the send buffer was full
static uint32_t logDiv = 0;
static uint8_t  lb[160];                   // record being built
static int      lbN = 0;

static uint64_t micros64() {
  static uint32_t last = 0, hi = 0;
  uint32_t m = micros();
  if (m < last) hi++;
  last = m;
  return ((uint64_t)hi << 32) | m;
}

static int fmtLen(const char* f) {
  int n = 3;
  for (; *f; f++) {
    switch (*f) {
      case 'B': case 'b': case 'M': n += 1; break;                       // M = flight mode (uint8)
      case 'H': case 'h': case 'C': case 'c': n += 2; break;              // c/C = int16 x 100
      case 'I': case 'i': case 'L': case 'E': case 'e': case 'f': case 'n': n += 4; break;   // L = lat/lon 1e-7 deg, e/E = int32 x 100
      case 'Q': case 'q': n += 8; break;
      case 'N': n += 16; break;
      case 'Z': n += 64; break;
    }
  }
  return n;
}

static void lbStart(uint8_t type) { lb[0] = 0xA3; lb[1] = 0x95; lb[2] = type; lbN = 3; }
static void lbRaw(const void* p, int n) { memcpy(lb + lbN, p, n); lbN += n; }
static void lbU8(uint8_t v)   { lb[lbN++] = v; }
static void lbU16(uint16_t v) { lbRaw(&v, 2); }
static void lbU32(uint32_t v) { lbRaw(&v, 4); }
static void lbF(float v)      { lbRaw(&v, 4); }
static void lbTime()          { uint64_t t = micros64(); lbRaw(&t, 8); }
static void lbStr(const char* s, int n) {               // fixed length, padded with zeros
  int k = 0;
  for (; k < n && s[k]; k++) lb[lbN + k] = (uint8_t)s[k];
  for (; k < n; k++) lb[lbN + k] = 0;
  lbN += n;
}
static bool lbSend() {
  if (LOG_SERIAL.availableForWrite() < lbN) { logDrops++; return false; }   // never block the flight loop
  LOG_SERIAL.write(lb, lbN);
  return true;
}

static void logMsg(const char* text) {
  lbStart(LOG_MSG); lbTime(); lbStr(text, 64); lbSend();
}
static void logEvent(const char* text) {        // event message during logging (e.g. transitions)
  if (logActive) logMsg(text);
}

// "Datum: 2026-11-13 14:05:33 UTC+01:00" (only with a known time)
static void logDateMsg() {
  uint32_t t = timeNow();
  if (!logActive || !t) return;
  char b[64], d[24];
  fmtTime(d, sizeof(d), t);
  long a = tzMin < 0 ? -tzMin : tzMin;
  snprintf(b, sizeof(b), "Date: %s UTC%c%02ld:%02ld", d, tzMin < 0 ? '-' : '+', a / 60, a % 60);
  logMsg(b);
}

static uint8_t logModeLast = 255, logArmLast = 255;    // last mode / armed state written to the log

static void logStart() {
  for (int i = 0; i < LOG_FMT_COUNT; i++) {
    const LogFmt& f = LOG_FMTS[i];
    lbStart(LOG_FMT);
    lbU8(f.id);
    lbU8((uint8_t)fmtLen(f.fmt));
    lbStr(f.name, 4);
    lbStr(f.fmt, 16);
    lbStr(f.cols, 64);
    lbSend();
  }
  logMsg(FW_VERSION);
  if (droneName[0]) {
    char b[64];
    snprintf(b, sizeof(b), "Name: %s", droneName);
    logMsg(b);
  }
  char b[64];
  snprintf(b, sizeof(b), "Frame: %s", activeMixer().name);
  logMsg(b);
  logActive = true;
  logDateMsg();
  logModeLast = 255; logArmLast = 255;                      // MODE and EV are written with the next records
  logParamNext = 0;
  logDrops = 0;
  logDiv = 0;
}

static void logRecords(uint32_t loopUs) {
  const float* tar = rateSp;
  // MODE / EV on change (and at the start of the log)
  uint8_t md = angleMode ? 0 : 1;
  if (md != logModeLast) { logModeLast = md; lbStart(LOG_MODE); lbTime(); lbU8(md); lbU8(md); lbU8(0); lbSend(); }
  uint8_t ar = armed ? 1 : 0;
  if (ar != logArmLast) { logArmLast = ar; lbStart(LOG_EV); lbTime(); lbU8(ar ? 10 : 11); lbSend(); }
  // ATT
  lbStart(LOG_ATT); lbTime(); lbF(roll_deg); lbF(pitch_deg); lbF(yaw_deg); lbSend();
  // RATE
  lbStart(LOG_RATE); lbTime();
  for (int a = 0; a < 3; a++) { lbF(tar[a]); lbF(gyroB[a]); lbF(pidOut[a]); }
  lbSend();
  // PIDR / PIDP / PIDY
  for (int a = 0; a < 3; a++) {
    lbStart((uint8_t)(LOG_PIDR + a)); lbTime();
    lbF(tar[a]); lbF(gyroB[a]); lbF(tar[a] - gyroB[a]); lbF(pidP[a]); lbF(integ[a]); lbF(pidD[a]); lbF(pidF[a]);
    lbSend();
  }
  // IMU
  lbStart(LOG_IMU); lbTime();
  for (int a = 0; a < 3; a++) lbF(gyroB[a]);
  for (int a = 0; a < 3; a++) lbF(accB[a]);
  lbSend();
  // RCIN
  lbStart(LOG_RCIN); lbTime();
  for (int c = 0; c < 6; c++) lbU16(rc[c]);
  lbSend();
  // RCOU
  lbStart(LOG_RCOU); lbTime();
  for (int i = 0; i < 4; i++) lbF(motorCmd[i]);
  for (int i = 0; i < 4; i++) lbF(servoCmd[i]);
  lbF(motorCmd[4]);
  lbSend();
  // STAT
  lbStart(LOG_STAT); lbTime();
  lbU8(armed ? 1 : 0); lbU8(angleMode ? 1 : 0); lbU8(rcLinkOk() ? 1 : 0);
  lbF(thrNorm); lbU16((uint16_t)(loopUs > 65535 ? 65535 : loopUs)); lbU32(logDrops);
  lbSend();
  // NTCH
  lbStart(LOG_NTCH); lbTime(); lbF(dynShown(0)); lbF(dynShown(1)); lbF(dynShown(2)); lbSend();
  // BAT at 10 Hz (battery voltage changes slowly)
  static uint32_t batLogMs = 0;
  if ((uint32_t)(millis() - batLogMs) >= 100) {
    batLogMs = millis();
    lbStart(LOG_BAT); lbTime(); lbU8(0); lbF(batPresent() ? vbat : 0.0f); lbF(batCellV()); lbF((float)batCellCount());
    lbF(curOn() ? curA : 0.0f); lbF(batMah); lbF(batRemPct()); lbSend();
    if (rxProto > 0.5f && crsfLsMs && (uint32_t)(millis() - crsfLsMs) < 1000) {
      lbStart(LOG_RSSI); lbTime(); lbF((float)crsfRssi); lbF((float)crsfLq); lbSend();
    }
  }
  // GPS: each new solution (up to 10 Hz)
  static uint32_t gpsLogged = 0;
  if (gps.solutions != gpsLogged && gps.fix > 0) {
    gpsLogged = gps.solutions;
    uint32_t gms = 0; uint16_t gwk = 0;
    if (gpsUtc) {                                          // GPS time: UTC + 18 leap seconds since 1980-01-06
      uint64_t t = ((uint64_t)gpsUtc + 18ULL - 315964800ULL) * 1000ULL + (uint32_t)(millis() - gpsUtcMs);
      gwk = (uint16_t)(t / 604800000ULL); gms = (uint32_t)(t % 604800000ULL);
    }
    lbStart(LOG_GPS); lbTime(); lbU8(gps.fix); lbU32(gms); lbU16(gwk); lbU8(gps.sats); lbU16((uint16_t)(int16_t)lroundf(gps.hdop * 100.0f));
    lbU32((uint32_t)gps.lat); lbU32((uint32_t)gps.lon); lbU32((uint32_t)(int32_t)lroundf(gps.altM * 100.0f));
    lbF(gps.spd); lbF(gps.crs); lbF(gps.velD); lbU8(1);
    lbSend();
  }
  // TRAN (VTOL only): input, fader, tilt angle, pitch of the vehicle frame, setpoint rates in the control frame
  if (vtolOn) {
    lbStart(LOG_TRAN); lbTime();
    lbF(trCmd); lbF(trPos); lbF(trAngle); lbF(pitchBody); lbF(spCtrl[0]); lbF(spCtrl[1]); lbF(spCtrl[2]);
    lbSend();
    for (int a = 0; a < 3; a++) {               // forward flight controller (airplane frame)
      lbStart((uint8_t)(LOG_FWPR + a)); lbTime();
      lbF(rateSpFw[a]); lbF(gyroFw[a]); lbF(rateSpFw[a] - gyroFw[a]); lbF(pidPFw[a]); lbF(integFw[a]); lbF(pidDFw[a]); lbF(pidFFw[a]);
      lbSend();
    }
  }
}

// Once per control loop. loopUs = computation time of this pass.
static void IRAM_ATTR logUpdate(uint32_t loopUs) {
  int mode = (int)(logMode + 0.5f);
  bool want = (mode == 2) || (mode == 1 && armed);
  if (want && !logActive) logStart();
  logActive = want;
  if (!logActive) return;
  // all parameters once at the start, a few per loop
  for (int k = 0; k < 4 && logParamNext >= 0; k++) {
    if (logParamNext >= PARAM_COUNT) { logParamNext = -1; break; }
    const Param& p = PARAMS[logParamNext];
    lbStart(LOG_PARM); lbTime(); lbStr(p.name, 16); lbF(*p.ptr);
    if (!lbSend()) break;                                    // retry in the next loop
    logParamNext++;
  }
  uint32_t div = (uint32_t)(LOOP_HZ / (logRate < 10.0f ? 10.0f : logRate) + 0.5f);
  if (div < 1) div = 1;
  if (++logDiv >= div) {
    logDiv = 0;
    logRecords(loopUs);
  }
}

// =====================================================================
// 11c. BATTERY VOLTAGE (voltage divider on PIN_VBAT) AND CURRENT (sensor on PIN_CURR, since v0.43)
// =====================================================================
// Current sensor (cur_en = 1): analog Hall sensor with 3.3 V supply, e.g. Pololu ACS72981-100U3 (0..100 A,
// 26.4 mV/A, 0.33 V at 0 A). VCC to 3.3 V, GND, VIOUT to PIN_CURR (Teensy pad 24 = A10, ESP32 GPIO2). Current =
// (pin mV - cur_offset) / cur_scale. "curcal" (disarmed, battery in, motors off) measures cur_offset.
// The used capacity counts from plugging in the battery. With bat_capacity the remaining charge = charge at
// plug-in (from the resting cell voltage; from 4.10 V/cell on = full) minus the used mAh. Warning below
// bat_warn_pct (like the low voltage warning: OSD, LED, log, event list).


static void logEvent(const char* text);

// Open-pin test (see header): pulldown on for one 20 ms step, compare with the reading before
static bool     batPinOpen = false;      // no divider on the battery pin (pin floating)
static bool     batProbing = false;      // pulldown is on, the next reading is the test reading
static float    batProbeRef = 0.0f;      // pin voltage just before the test
static uint32_t batProbeMs = 0;

#if !WOVFC_TEENSY
// Pin voltage in V: mean of 2 readings, calibrated by the ESP32 core (eFuse calibration of the ADC)
static float batReadPin() {
  uint32_t mv = 0;
  for (int i = 0; i < 2; i++) mv += analogReadMilliVolts(PIN_VBAT);
  return (float)mv * 0.0005f;
}

#endif
// Current sensor output in mV (since v0.43)
static float curReadMv() {
#if WOVFC_TEENSY
  return analogRead(PIN_CURR) * (3300.0f / 4095.0f);
#else
  uint32_t mv = 0;
  for (int i = 0; i < 2; i++) mv += analogReadMilliVolts(PIN_CURR);
  return (float)mv * 0.5f;
#endif
}

// Current and used capacity, called by batUpdate() at 50 Hz
static void curUpdate(float dt, bool plugged) {
  if (!curOn()) { curA = 0.0f; curPinMv = 0.0f; return; }
  float mv = curReadMv();
  curPinMv = (curPinMv <= 0.0f) ? mv : curPinMv + (mv - curPinMv) * (dt / 0.5f);
  float a = (mv - curOffset) / curScale;
  curA += (a - curA) * (dt / 0.2f);
  if (plugged) batMah = 0.0f;                                  // new battery: count from zero
  bool count = batPresent() || (batPinOpen && armed);          // without voltage divider: only while armed
  if (count && curA > 0.0f) batMah += curA * dt * (1000.0f / 3600.0f);
}
// Call once per control loop; reads the ADC at 50 Hz
static void batUpdate() {
  uint32_t ms = millis();
  if ((uint32_t)(ms - batLastMs) < 20) return;
  float dt = (ms - batLastMs) * 0.001f;
  if (batLastMs == 0) dt = 0.02f;
  batLastMs = ms;
#if WOVFC_TEENSY
  float pinV = analogRead(PIN_VBAT) * (3.3f / 4095.0f);
#else
  float pinV = batReadPin();
#endif
  if (batProbing) {                                            // test reading with pulldown
#if WOVFC_TEENSY
    pinMode(PIN_VBAT, INPUT);                                  // back to a plain input without pull resistor
#else
    gpio_pulldown_dis((gpio_num_t)PIN_VBAT);                   // back to a plain input without pull resistor
#endif
    batProbing = false;
    // open: drops below half (100 nF on the pin discharges with 100 kOhm, tau 10 ms) or was near 0 anyway
    batPinOpen = (batProbeRef > 0.15f) ? (pinV < 0.5f * batProbeRef) : batPinOpen;
    return;                                                    // this reading is not a battery value
  }
  if (!armed && (uint32_t)(ms - batProbeMs) >= 1000) {         // test once per second, never while armed
    batProbeMs = ms;
    batProbeRef = pinV;
    batProbing = true;
#if WOVFC_TEENSY
    pinMode(PIN_VBAT, INPUT_PULLDOWN);
#else
    gpio_pulldown_en((gpio_num_t)PIN_VBAT);                    // internal pulldown (approx. 45 kOhm on the ESP32-S3)
#endif
  }
  float v = batPinOpen ? 0.0f : pinV * batDiv;
  if (vbat < 0.5f || fabsf(v - vbat) > 3.0f) vbat = v;        // start / battery plugged in: jump
  else vbat += (v - vbat) * (dt / 0.5f);                       // smoothing, time constant 0.5 s
  // automatic cell count: once, after the battery has been present for 1 s, not while armed
  bool plugged = batPresent() && batPresentS == 0.0f;         // battery just plugged in
  if (batPresent()) batPresentS += dt; else { batPresentS = 0; if (!armed) batCellsAuto = 0; }
  if (batCellsAuto == 0 && batPresentS >= 1.0f && !armed) {
    int c = (int)ceilf(vbat / 4.4f);                           // up to 4.4 V per cell: full HV cells (4.35 V) still fit
    if (c < 1) c = 1;
    if (c > 8) c = 8;
    batCellsAuto = c;
  }
  // charge at plug-in (since v0.43): resting voltage after 1 s; from 4.10 V/cell on the battery counts as full
  static bool startTaken = false;
  if (plugged) { startTaken = false; batCapLow = false; }
  if (!startTaken && batPresentS >= 1.0f && !armed) {
    startTaken = true;
    float cv = batCellV();
    batStartPct = (cv <= 0.0f || cv >= 4.10f) ? 100.0f : batPctFromCell(cv);
  }
  curUpdate(dt, plugged);
  // remaining charge below bat_warn_pct (since v0.43): warning at once (the value only goes down)
  float rp = batRemPct();
  if (armed && !batCapLow && batWarnPct > 0.5f && rp >= 0.0f && rp < batWarnPct) {
    batCapLow = true;
    if (!batLow) {
      batLow = true;
      char b[64];
      snprintf(b, sizeof(b), "Battery low: %.0f %% left (%.0f mAh used)", rp, batMah);
      logEvent(b);
      evAdd(EV_BATLOW, (int16_t)lroundf(batCellV() * 100), (int16_t)lroundf(vbat * 10));
      logAll("I,%s\n", b);
    }
  }
  // low voltage warning while armed (2 s below bat_warn), stays until disarm
  if (!armed) { batLow = false; batCapLow = false; batLowTimer = 0; return; }
  if (batWarn > 0.05f && batPresent() && batCellCount() > 0 && batCellV() < batWarn) {
    batLowTimer += dt;
    if (batLowTimer >= 2.0f && !batLow) {
      batLow = true;
      char b[64];
      snprintf(b, sizeof(b), "Battery low: %.2f V (%.2f V/cell)", vbat, batCellV());
      logEvent(b);
      evAdd(EV_BATLOW, (int16_t)lroundf(batCellV() * 100), (int16_t)lroundf(vbat * 10));
      logAll("I,%s\n", b);
    }
  } else {
    batLowTimer = 0;
  }
}

// =====================================================================
// 12. LED
// =====================================================================

#if !WOVFC_TEENSY
// Status LED = RGB LED of the ESP32-S3-Zero (GPIO21), shown in blue: blue is the same with RGB and GRB colour
// order. Written only on a change (one RMT transfer, approx. 30 us).
static void statusLed(bool on) {
  static int last = -1;
  if ((int)on == last) return;
  last = on ? 1 : 0;
  rgbLedWrite(PIN_LED, 0, 0, on ? 60 : 0);
}

#endif
static void updateLed() {
  uint32_t ms = millis();
  bool on;
  if (!calibOK || imuError) on = ((ms / 100) % 2) == 0;       // fast blinking = error
  else if (armed && batLow) on = ((ms / 125) % 2) == 0;      // fast blinking while armed = battery low
  else if (armed)           on = true;                        // steady on = armed
  else                      on = (ms % 1000) < 100;           // short flash = ready, not armed
  statusLed(on);
}

// =====================================================================
// 12b. RGB LED STRIP (WS2812B / SK6812 on PIN_LEDSTRIP, since v0.33; Teensy only, not on the ESP32 board)
// =====================================================================
// Same LEDs as for Betaflight: 5 V and GND from the BEC, data from PIN_LEDSTRIP to DI of the first LED (arrow direction),
// further LEDs chained DO -> DI. All LEDs show the same colour. 3.3 V data is enough for most WS2812B (as with
// Betaflight); 330 Ohm in the data line close to the FC is recommended. Colour order GRB.
#if WOVFC_TEENSY
// Software timing via the CPU cycle counter like DShot: 24 bits = 30 us per LED with interrupts off, interrupts are
// enabled between LEDs (the UART FIFOs bridge 30 us easily). Sent only on a change (and every 0.5 s as refresh).
#else
// Output with the RMT peripheral (since v0.40): the loop only fills a buffer, the hardware sends it.
// Sent only on a change (and every 0.5 s as refresh).
#endif
//
// Status (first matching line wins), code in brackets = ledState (TG line, configurator):
//   battery below bat_warn - 0.2 V per cell     red, fast blinking (4 Hz)          (1)
//   battery below bat_warn                      red, slow blinking (1 Hz)          (2)
//   no radio link                               blue, blinking (2 Hz)              (3)
//   IMU error / not calibrated                  red, steady                        (4)
//   ESC calibration running                     white, blinking (2 Hz)             (5)
//   disarmed, arming blocked                    yellow, steady                     (6)
//   disarmed, ready                             green, breathing (2 s)             (7)
//     ... GPS on but no 3D fix                  plus a short yellow flash          (8)
//   armed, ANGLE                                green, steady                      (9)
//   armed, RATE                                 cyan, steady                       (10)
//   armed, transition / forward flight          violet, steady                     (11)
// Battery while armed: 2 s below the threshold (as batLow), stays until disarm. Disarmed: resting voltage, 2 s.
static bool     ledInit = false;
#if !WOVFC_TEENSY
static bool     ledRmtOk = false;
static rmt_data_t ledBuf[16 * 24];               // one RMT symbol per bit
#endif
static int      ledSentCount = 0;
static uint8_t  ledSent[3] = {0, 0, 0};
static uint32_t ledSentMs = 0, ledCalcMs = 0;
static float    ledBatT[2] = {0, 0};
static bool     ledBat[2] = {false, false};      // [0] below bat_warn, [1] below bat_warn - 0.2

#if WOVFC_TEENSY
static void ledSendAll(uint8_t r, uint8_t g, uint8_t b, int n) {
  volatile uint32_t* setR = portSetRegister(PIN_LEDSTRIP);
  volatile uint32_t* clrR = portClearRegister(PIN_LEDSTRIP);
  const uint32_t mask = digitalPinToBitMask(PIN_LEDSTRIP);
  const uint32_t bitCyc = F_CPU_ACTUAL / 800000UL;  // 1.25 us
  const uint32_t t0h = (bitCyc * 8) / 25;           // 0.40 us
  const uint32_t t1h = (bitCyc * 16) / 25;          // 0.80 us
  const uint32_t word = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;   // GRB, MSB first
  for (int k = 0; k < n; k++) {
    noInterrupts();
    uint32_t tb = ARM_DWT_CYCCNT + 20;
    for (int i = 23; i >= 0; i--) {
      while ((int32_t)(ARM_DWT_CYCCNT - tb) < 0) {}
      *setR = mask;
      const uint32_t th = (word & (1UL << i)) ? t1h : t0h;
      while ((ARM_DWT_CYCCNT - tb) < th) {}
      *clrR = mask;
      tb += bitCyc;
    }
    while ((int32_t)(ARM_DWT_CYCCNT - tb) < 0) {}   // finish the low phase of the last bit
    interrupts();
  }
}
#else
// nColour LEDs in the colour, then black up to nTotal. RMT ticks of 0.1 us: "0" = 0.4 us high + 0.9 us low,
// "1" = 0.8 us high + 0.5 us low. Returns false if the previous transfer is still running (try again later).
static bool ledSend(uint8_t r, uint8_t g, uint8_t b, int nColour, int nTotal) {
  if (!ledRmtOk || !rmtTransmitCompleted(PIN_LEDSTRIP)) return false;
  if (nTotal > 16) nTotal = 16;
  if (nTotal <= 0) return true;
  const uint32_t word = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;   // GRB, MSB first
  int k = 0;
  for (int led = 0; led < nTotal; led++) {
    const uint32_t w = led < nColour ? word : 0;
    for (int i = 23; i >= 0; i--) {
      const bool one = (w >> i) & 1;
      ledBuf[k].level0 = 1;
      ledBuf[k].duration0 = one ? 8 : 4;
      ledBuf[k].level1 = 0;
      ledBuf[k].duration1 = one ? 5 : 9;
      k++;
    }
  }
  return rmtWriteAsync(PIN_LEDSTRIP, ledBuf, (size_t)k);
}
#endif

static void ledBatUpdate(float dt) {
  float cv = batCellV();
  bool valid = batWarn > 0.05f && batPresent() && batCellCount() > 0;
  if (!armed) { ledBatT[0] = ledBatT[1] = 0; }       // disarmed: no latch, re-evaluated below
  for (int i = 0; i < 2; i++) {
    float thr = batWarn - (i ? 0.2f : 0.0f);
    bool below = valid && cv < thr;
    if (armed) {
      if (below) ledBatT[i] += dt; else ledBatT[i] = 0;
      if (ledBatT[i] >= 2.0f) ledBat[i] = true;      // latched until disarm
    } else {
      static float dis[2] = {0, 0};
      if (below) dis[i] += dt; else dis[i] = 0;
      ledBat[i] = dis[i] >= 2.0f;
    }
  }
  if (armed && batCapLow) {                          // since v0.43: remaining charge below bat_warn_pct
    ledBat[0] = true;
    float rp = batRemPct();
    if (rp >= 0.0f && rp < batWarnPct * 0.5f) ledBat[1] = true;
  }
}

static void ledStripUpdate() {
#if !WOVFC_TEENSY
  if (PIN_LEDSTRIP < 0) { ledState = 0; return; }   // no LED strip on this hardware
#endif
  uint32_t ms = millis();
  if (!ledInit) {
#if WOVFC_TEENSY
    pinMode(PIN_LEDSTRIP, OUTPUT);                   // takes the pin back from Serial4 (RX4 unused)
    digitalWriteFast(PIN_LEDSTRIP, LOW);
#else
    ledRmtOk = rmtInit(PIN_LEDSTRIP, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);   // 0.1 us ticks
    if (!ledRmtOk) logAll("I,ERROR: LED strip (RMT on GPIO%d) not available\n", PIN_LEDSTRIP);
#endif
    ledInit = true;
  }
  if ((uint32_t)(ms - ledCalcMs) < 20) return;      // 50 Hz is plenty for blinking and breathing
  float dt = (ms - ledCalcMs) * 0.001f;
  if (dt > 0.2f) dt = 0.2f;
  ledCalcMs = ms;
  ledBatUpdate(dt);

  int n = (int)(ledCount + 0.5f);
  if (n < 0) n = 0;
  if (n > 16) n = 16;

  // status -> code, colour and pattern
  bool link = rcLinkOk();
  int st;
  if (ledBat[1]) st = 1;
  else if (ledBat[0]) st = 2;
  else if (!link) st = 3;
  else if (!calibOK || imuError) st = 4;
  else if (escCalState != 0) st = 5;
  else if (!armed && armBlocked) st = 6;
  else if (!armed) st = (gpsEn > 0.5f && gps.lastMs != 0 && gps.fix < 3) ? 8 : 7;
  else if (vtolOn && trPos > 0.02f) st = 11;
  else st = angleMode ? 9 : 10;
  ledState = n > 0 ? st : 0;

  static const uint8_t COL[12][3] = {
    {0, 0, 0}, {255, 0, 0}, {255, 0, 0}, {0, 0, 255}, {255, 0, 0}, {255, 255, 255}, {255, 150, 0},
    {0, 255, 0}, {0, 255, 0}, {0, 255, 0}, {0, 255, 255}, {170, 0, 255}};
  float k = 1.0f;                                    // pattern: brightness factor 0..1
  switch (st) {
    case 1: k = (ms % 250) < 125 ? 1.0f : 0.0f; break;
    case 2: k = (ms % 1000) < 500 ? 1.0f : 0.0f; break;
    case 3: case 5: k = (ms % 500) < 250 ? 1.0f : 0.0f; break;
    case 7: case 8: {
      float ph = (ms % 2000) / 2000.0f;               // breathing: 10 .. 100 %
      k = 0.1f + 0.9f * 0.5f * (1.0f - cosf(ph * 2.0f * PI));
      break;
    }
    default: k = 1.0f;
  }
  uint8_t c[3];
  for (int i = 0; i < 3; i++) c[i] = COL[st][i];
  if (st == 8 && (ms % 2000) < 120) { c[0] = 255; c[1] = 150; c[2] = 0; k = 1.0f; }   // GPS: yellow flash
  float sc = k * ledBright / 100.0f;
  if (sc < 0.0f) sc = 0.0f;
  if (sc > 1.0f) sc = 1.0f;
  for (int i = 0; i < 3; i++) c[i] = (uint8_t)(c[i] * sc + 0.5f);
  if (n == 0) c[0] = c[1] = c[2] = 0;

  // send on change, on a change of led_count (switch off LEDs no longer used) and every 0.5 s as a refresh
  int sendN = n;
  if (n != ledSentCount) sendN = 16;
  bool same = c[0] == ledSent[0] && c[1] == ledSent[1] && c[2] == ledSent[2] && n == ledSentCount;
  if (same && (uint32_t)(ms - ledSentMs) < 500) return;
  if (sendN == 0 && same) return;
#if WOVFC_TEENSY
  if (sendN == 16 && n < 16) {                       // first the unused LEDs dark: n coloured + rest black
    ledSendAll(0, 0, 0, 16);
    delayMicroseconds(300);                          // reset/latch
  }
  if (n > 0) ledSendAll(c[0], c[1], c[2], n);
#else
  // count changed: n coloured + the rest black (LEDs no longer used go dark), in one transfer
  if (!ledSend(c[0], c[1], c[2], n, sendN)) return;  // RMT still busy: next time
#endif
  ledSent[0] = c[0]; ledSent[1] = c[1]; ledSent[2] = c[2];
  ledSentCount = n;
  ledSentMs = ms;
}

// =====================================================================
// 13. SETUP AND LOOP
// =====================================================================

// =====================================================================
// 11f. ESC THROTTLE CALIBRATION (PWM / OneShot125, since v0.33)
// =====================================================================
// Analog ESCs (PWM, OneShot125) learn their throttle range: they must see the MAXIMUM pulse when they power up,
// confirm it with tones, then see the MINIMUM pulse, confirm again. DShot has fixed values and needs none of this.
// ALWAYS WITHOUT PROPELLERS: an ESC that is already powered and armed would run at full throttle.
//
//   Live ("esccal start [hold s]"): the FC must be powered separately (USB), the flight battery unplugged.
//     With a voltage divider the FC refuses to start while a battery is measured, detects the plugged battery
//     and drops to minimum after the hold time (2..10 s, default 4). Without a divider: button "low".
//     The configurator renews with "esccal keep" (twice per second); without renewal for 1.5 s -> minimum.
//     Limit 2 minutes at maximum. Arming, motor test and firmware update are blocked meanwhile.
//   At the next power-up ("esccal boot [hold s]"): for an FC powered from the flight battery (BEC). A flag in
//     EEPROM (address 1070) makes the FC send the maximum right at the next start (before the IMU calibration),
//     for the hold time, then the minimum. The flag is cleared at once, so it only happens one time.
//
// Hold time: BLHeli plays the "maximum stored" tones about 2..3 s after power-up. Do not stay at maximum much
// longer, otherwise some ESCs enter their programming mode (tone sequences, settings change on throttle down).
const int EE_ESCCAL_ADDR = 1070;               // [ 'E' ][ 'C' ][hold s], after the name block (1040..1067)
static uint32_t escCalStartMs = 0, escCalKeepMs = 0, escCalBatMs = 0, escCalLowMs = 0;
static float    escCalHoldS = 4.0f;
static float    escCalProto = 0.0f;
static bool     escCalBatSense = false;        // voltage divider fitted: the battery can be detected

static float escCalHoldArg(const char* a) {
  float h = a ? (float)atof(a) : 4.0f;
  if (!(h >= 2.0f)) h = (a ? 2.0f : 4.0f);
  if (h > 10.0f) h = 10.0f;
  return h;
}

static void escCalSetMin(const char* why) {
  escCalHigh = false;
  escCalState = 2;
  escCalLowMs = millis();
  for (int i = 0; i < NMOT; i++) motorCmd[i] = 0.0f;
  motorsOutput();
  logAll("I,ESC calibration: throttle to minimum (%s). The ESCs confirm with beeps.\n", why);
}

static void escCalStatus() {
  long sinceBat = escCalBatMs ? (long)(millis() - escCalBatMs) : -1L;
  reply("EC,%d,%d,%.2f,%ld,%.1f\n", escCalState, escCalBatSense ? 1 : 0, batPresent() ? vbat : 0.0f, sinceBat, escCalHoldS);
}

static void IRAM_ATTR escCalUpdate() {
  if (escCalState == 0) return;
  uint32_t ms = millis();
  if (escCalState == 1) {
    if (armed || escIsDshot() || escProto != escCalProto) { escCalSetMin("aborted, protocol changed"); return; }
    if (escCalBatSense && escCalBatMs == 0 && batPresent()) {
      escCalBatMs = ms;
      logAll("I,ESC calibration: battery detected (%.1f V), maximum for %.0f s\n", vbat, escCalHoldS);
    }
    if (escCalBatMs && (uint32_t)(ms - escCalBatMs) >= (uint32_t)(escCalHoldS * 1000.0f)) escCalSetMin("hold time over");
    else if ((uint32_t)(ms - escCalKeepMs) > 1500) escCalSetMin("no connection to the configurator");
    else if ((uint32_t)(ms - escCalStartMs) > 120000UL) escCalSetMin("time limit 2 min");
  } else if ((uint32_t)(ms - escCalLowMs) > 6000) {
    escCalState = 0;
    logAll("I,ESC calibration finished. Check the throttle on the radio: motor test in the tab Test (without propellers).\n");
  }
}

// Reads the power-up flag and clears it; returns the hold time in seconds (0 = no calibration)
static uint8_t escCalBootTake() {
  int a = EE_ESCCAL_ADDR;
  if (EEPROM.read(a) != 'E' || EEPROM.read(a + 1) != 'C') return 0;
  uint8_t h = EEPROM.read(a + 2);
  eeWrite(a, 0xFF);
  eeWrite(a + 1, 0xFF);
  eeCommit();
  if (h < 2) h = 2;
  if (h > 10) h = 10;
  return h;
}

static void escCalBootRun(uint8_t holdS) {
  escCalState = 1;
  escCalHoldS = holdS;
  logAll("I,ESC calibration at power-up: maximum for %u s (%s)\n", holdS, escName());
  statusLed(true);
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < (uint32_t)holdS * 1000UL) {
    motorsOutput();                                // PWM keeps running in hardware, this is just for safety
    linkService();
    delay(5);
  }
  escCalSetMin("after power-up");
}

static bool escCalCheck(bool forStart) {
  if (armed) { reply("ERR,ESC calibration only when disarmed\n"); return false; }
  if (rc[CH_ARM] > ARM_SWITCH_US) { reply("ERR,switch the arm switch off first\n"); return false; }
  if (escIsDshot()) { reply("ERR,not needed with DShot: the throttle values are fixed (PWM and OneShot125 only)\n"); return false; }
  if (forStart && !batPinOpen && batPresent()) {
    reply("ERR,unplug the battery first (measured %.1f V). Power the FC via USB for this or use 'esccal boot'\n", vbat);
    return false;
  }
  return true;
}

static void escCalCommand(const char* a1, const char* a2) {
  if (a1 == nullptr || strcmp(a1, "status") == 0) { escCalStatus(); return; }
  if (strcmp(a1, "start") == 0) {
    if (!escCalCheck(true)) return;
    escCalHoldS = escCalHoldArg(a2);
    escCalProto = escProto;
    escCalBatSense = !batPinOpen;
    escCalStartMs = escCalKeepMs = millis();
    escCalBatMs = 0;
    mtestMotor = 0;
    escCalState = 1;
    escCalHigh = true;
    for (int i = 0; i < nMotOut(); i++) motorCmd[i] = 1.0f;
    motorsOutput();
    logAll("I,ESC calibration: maximum on all motor outputs (%s). Now plug in the battery.\n", escName());
    reply("OK,esccal,start\n");
    escCalStatus();
  } else if (strcmp(a1, "keep") == 0) {
    if (escCalState == 1) escCalKeepMs = millis();
    escCalStatus();
  } else if (strcmp(a1, "low") == 0) {
    if (escCalState == 1) escCalSetMin("button");
    escCalStatus();
  } else if (strcmp(a1, "stop") == 0) {
    if (escCalState == 1) escCalSetMin("aborted");
    escCalState = 0;
    reply("OK,esccal,stop\n");
    escCalStatus();
  } else if (strcmp(a1, "boot") == 0) {
    if (!escCalCheck(false)) return;
    uint8_t h = (uint8_t)lroundf(escCalHoldArg(a2));
    eeWrite(EE_ESCCAL_ADDR, 'E');
    eeWrite(EE_ESCCAL_ADDR + 1, 'C');
    eeWrite(EE_ESCCAL_ADDR + 2, h);
    eeCommit();
    logAll("I,ESC calibration requested for the next power-up (maximum %u s). Propellers off, unplug and plug in the battery again.\n", h);
    reply("OK,esccal,boot,%u\n", h);
  } else if (strcmp(a1, "bootcancel") == 0) {
    eeWrite(EE_ESCCAL_ADDR, 0xFF);
    eeWrite(EE_ESCCAL_ADDR + 1, 0xFF);
    eeCommit();
    reply("OK,esccal,bootcancel\n");
  } else {
    reply("ERR,esccal start [s] | keep | low | stop | boot [s] | bootcancel\n");
  }
}

// =====================================================================
// 12d. FPV OSD (since v0.38). Teensy: MSP DisplayPort on Serial7 (drawn here). ESP32 #1: data block for ESP32 #2,
//      which draws the picture (since v0.40). Parameters, demo and statistics are the same on both.
// =====================================================================
#if WOVFC_TEENSY
// For digital FPV systems that draw the OSD themselves: DJI Air Unit / Vista with wtfos and msp-osd, HDZero,
// Walksnail. The video transmitter polls the FC with MSP v1 requests ("$M<"); wovFC answers like Betaflight 4.4
// ("BTFL"), so the goggles use the Betaflight font (font_btfl_hd.bin / font_btfl.bin on the SD card of the
// goggles). Ten times per second the FC sends the screen with MSP_DISPLAYPORT (command 182): heartbeat, clear,
// one write per element, draw. The Betaflight font has no lower case letters, so all texts are upper case ASCII.
//
// Wiring: Teensy TX7 = pad 29 -> RX of the air unit, RX7 = pad 28 <- TX of the air unit, GND to GND.
// The air unit gets its power from the flight battery (DJI Air Unit V1: 7.4 to 17.6 V), never from the FC.
//
// Grid HD 50 x 18 only. Elements (layout: see osdRender):
//   top left      GPS satellites, ELRS transmit power (mW) and link quality
//   top centre    latitude / longitude with 5 decimals, heading
//   top right     flight time of this flight (last flight when disarmed)
//   left middle   battery voltage, cell voltage, estimated charge in %
//   middle        ground speed (km/h), height above home (m), warnings: IMU error, failsafe, low battery,
//                 arming blocked, disarmed
//   lower part    roll and pitch in degrees, flight mode ANGLE / RATE, transition, arrow to home and distance
//   centre        artificial horizon (since v0.39)
// Since v0.39 every element can be moved or hidden (osd_<element>_pos), the grid can be 60 x 22 (osd_res) and the
// FC can claim to be ArduPilot (osd_font = 1) so the goggles use font_ardu_hd.png (dotted horizon).
// A free switch (osd_ch) hides the OSD in flight; the low battery warning stays, without radio link all is shown.
// Artificial horizon since v0.39 (osdHorizon). Without a compass the heading comes from the IMU
// yaw, aligned with the GPS course while the vehicle moves faster than 5 m/s (18 km/h); until then heading and
// home arrow are not shown, only the distance. The font has upper case letters only: "MW" means milliwatt.

// Font symbols (since v0.39 selectable with osd_font). The goggles choose the font by the firmware the FC claims
// to be (MSP_FC_VARIANT): "BTFL" -> font_btfl_hd.png, "ARDU" -> font_ardu_hd.png. Codes: Betaflight
// osd_symbols.h and ArduPilot AP_OSD_Backend.h. osdSymbols() sets them (osdBegin).
uint8_t OSY_M, OSY_HOMEFLAG, OSY_SAT_L, OSY_SAT_R, OSY_SPEED, OSY_ALT, OSY_ALT_UNIT, OSY_LAT, OSY_BATT_FULL;
uint8_t OSY_LON, OSY_FLY_M, OSY_KPH;
static bool osdArdu() { return osdFont > 0.5f; }
static void osdSymbols() {
  OSY_SAT_L = 0x1E; OSY_SAT_R = 0x1F; OSY_BATT_FULL = 0x90; OSY_FLY_M = 0x9C;    // the same in both fonts
  if (osdArdu()) {
    OSY_M = 0xB9; OSY_HOMEFLAG = 0xBF; OSY_SPEED = 0xE2; OSY_KPH = 0xA1;        // m, home, ground speed, km/h
    OSY_ALT = 0; OSY_ALT_UNIT = 0xB1;                                             // height: value + mountain/m
    OSY_LAT = 0xA6; OSY_LON = 0xA7;
  } else {
    OSY_M = 0x0C; OSY_HOMEFLAG = 0x11; OSY_SPEED = 0x70; OSY_KPH = 0x9E;
    OSY_ALT = 0x7F; OSY_ALT_UNIT = 0x0C;                                          // height: mountain + value + m
    OSY_LAT = 0x89; OSY_LON = 0x98;
  }
}
// Arrow in 16 directions, h: 0 = straight ahead, clockwise. Betaflight: south first, counter-clockwise;
// ArduPilot: up first, clockwise.
static char osdArrow(int h) { return osdArdu() ? (char)(0x60 + h % 16) : (char)(0x60 + (16 - h + 8) % 16); }
// Roll / pitch with symbol. Betaflight: fixed symbol and the signed value; ArduPilot: the symbol shows the
// direction (roll right / left, nose up / down), the value without sign.
static void osdAngleStr(char* b, size_t n, int v, bool isRoll) {
  if (!osdArdu()) { snprintf(b, n, "%c%4d", isRoll ? 0x14 : 0x15, v); return; }
  uint8_t sym = isRoll ? (v > 0 ? 0xEA : v < 0 ? 0xEB : 0x2D) : (v > 0 ? 0xEC : v < 0 ? 0xED : 0x7C);
  snprintf(b, n, "%c%4d", sym, v < 0 ? -v : v);
}
// Height above home: Betaflight mountain + value + m, ArduPilot value + "mountain/m" (valid = false: ---)
static void osdAltStr(char* b, size_t n, int v, bool valid) {
  if (OSY_ALT) { if (valid) snprintf(b, n, "%c%d%c", OSY_ALT, v, OSY_M); else snprintf(b, n, "%c---%c", OSY_ALT, OSY_M); }
  else { if (valid) snprintf(b, n, "%d%c", v, OSY_ALT_UNIT); else snprintf(b, n, "---%c", OSY_ALT_UNIT); }
}

// little endian helpers for the MSP payloads
static void osdLe16(uint8_t* p, int32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void osdLe32(uint8_t* p, int32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

// One MSP v1 frame: '$' 'M' dir size cmd payload checksum (XOR of size, cmd and payload). Returns its length.
static uint16_t mspFrame(uint8_t* o, char dir, uint8_t cmd, const uint8_t* p, uint8_t n) {
  o[0] = '$'; o[1] = 'M'; o[2] = (uint8_t)dir; o[3] = n; o[4] = cmd;
  uint8_t c = n ^ cmd;
  for (uint8_t i = 0; i < n; i++) { o[5 + i] = p[i]; c ^= p[i]; }
  o[5 + n] = c;
  return (uint16_t)(n + 6);
}

// Answer to a request: sent at once if it fits into the transmit buffer, otherwise dropped (the air unit asks again)
static void osdReply(char dir, uint8_t cmd, const uint8_t* p, uint8_t n) {
  uint8_t o[80];
  if (n > sizeof(o) - 6) return;
  uint16_t len = mspFrame(o, dir, cmd, p, n);
  if (OSD_SERIAL.availableForWrite() >= (int)len) OSD_SERIAL.write(o, len);
}

// One DisplayPort message into the frame buffer of the current screen
static bool osdDp(const uint8_t* p, uint8_t n) {
  if ((size_t)osdOutN + n + 6 > sizeof(osdOut)) return false;
  osdOutN += mspFrame(osdOut + osdOutN, '>', 182, p, n);
  return true;
}

// Write text at column / row. Bytes >= 0x80 and below 0x20 are font symbols. Clipped at the screen edges.
static void osdText(int col, int row, const char* s) {
  if (row < 0 || row >= osdRows) return;
  int len = (int)strlen(s);
  if (col < 0) { if (-col >= len) return; s += -col; len += col; col = 0; }
  if (col >= osdCols) return;
  if (len > osdCols - col) len = osdCols - col;
  memcpy(&osdScr[row][col], s, (size_t)len);             // into the screen being composed, sent by osdFlush()
}

// Send the composed screen: only characters that changed since the last frame (like Betaflight), plus three rows
// completely per frame (repairs writes lost on the way to the goggles within 0.6 - 0.8 s). Clearing the screen and
// writing everything new in every frame made elements with changing values (roll with IMU noise) flicker
// when part of a frame got lost.
static void osdFlush() {
  uint8_t p[4 + 60];
  if (osdFull) {                                          // start or grid change: clear, then everything
    p[0] = 2;
    if (osdDp(p, 1)) { memset(osdSent, ' ', sizeof(osdSent)); osdFull = false; }
  }
  for (int k = 0; k < 3; k++) {                           // 3 rows differ everywhere: sent completely
    if (osdRefRow >= osdRows) osdRefRow = 0;               // (whole screen within 0.6 - 0.8 s)
    memset(osdSent[osdRefRow], 0, sizeof(osdSent[0]));
    osdRefRow++;
  }
  for (int r = 0; r < osdRows; r++) {
    int c = 0;
    while (c < osdCols) {
      if (osdScr[r][c] == osdSent[r][c]) { c++; continue; }
      int st = c, en = c, k = c + 1;
      while (k < osdCols) {                               // one write for the run; gaps of up to 4 equal characters
        if (osdScr[r][k] != osdSent[r][k]) { en = k; k++; }   // are cheaper to send along than a new message
        else if (k - en <= 4) k++;
        else break;
      }
      int len = en - st + 1;
      p[0] = 3; p[1] = (uint8_t)r; p[2] = (uint8_t)st; p[3] = 0;   // write string, attribute 0 (font page 1)
      memcpy(p + 4, &osdScr[r][st], (size_t)len);
      if (osdDp(p, (uint8_t)(4 + len))) memcpy(&osdSent[r][st], &osdScr[r][st], (size_t)len);
      else osdFull = true;                                // frame buffer full: send everything next time
      c = en + 1;
    }
  }
  p[0] = 4; osdDp(p, 1);                                  // draw
}

// OSD elements: width in characters (box in the configurator) and alignment of the text in the box
// (0 = left, 1 = centre, 2 = right). Must match OSD_EL in the configurator.
static const uint8_t OSD_EL_W[OE_COUNT]  = {4, 24, 7, 6, 7, 7, 9, 6, 9, 5, 6, 14, 5, 5, 5, 10, 8, 3, 6, 8};
static const uint8_t OSD_EL_AL[OE_COUNT] = {0,  1, 1, 2, 0, 0, 0, 0, 0, 0, 0,  1, 0, 0, 1,  1, 1, 1, 0, 0};

// Standard position (top left of the box) for the current grid: HD 50 x 18 as before; with FHD 60 x 22 the
// middle block moves 2 rows down, the lower block 4 rows, elements on the right stay at the right edge.
static void osdElDefault(int id, int& x, int& y) {
  const int C = osdCols, rM = (osdRows - 18) / 2, rB = osdRows - 18, w = OSD_EL_W[id];
  switch (id) {
    case OE_SATS:   x = 1;           y = 0;       break;
    case OE_LATLON: x = (C - w) / 2; y = 0;       break;
    case OE_HDG:    x = (C - w) / 2; y = 1;       break;
    case OE_TIME:   x = C - 1 - w;   y = 0;       break;
    case OE_MW:     x = 1;           y = 1;       break;
    case OE_LQ:     x = 1;           y = 2;       break;
    case OE_VBAT:   x = 1;           y = 6 + rM;  break;
    case OE_CELL:   x = 1;           y = 7 + rM;  break;
    case OE_BATT:   x = 1;           y = 8 + rM;  break;
    case OE_CURR:   x = 1;           y = 9 + rM;  break;
    case OE_MAH:    x = 1;           y = 10 + rM; break;
    case OE_SPEED:  x = 11;          y = 8 + rM;  break;
    case OE_ALT:    x = C - 14;      y = 8 + rM;  break;
    case OE_WARN:   x = (C - w) / 2; y = 11 + rM; break;
    case OE_ROLL:   x = 1;           y = 13 + rB; break;
    case OE_PITCH:  x = 1;           y = 14 + rB; break;
    case OE_MODE:   x = (C - w) / 2; y = 14 + rB; break;
    case OE_TRANS:  x = (C - w) / 2; y = 15 + rB; break;
    case OE_AH:     x = C / 2 - 1;   y = osdRows / 2; break;  // artificial horizon: centre mark in the middle
    default:        x = (C - w) / 2; y = 17 + rB; break;     // OE_HOME
  }
}
static bool osdElOn(int id) { return ((int)osdPos[id] & 4096) == 0; }
static void osdElPos(int id, int& x, int& y) {
  int v = (int)osdPos[id];
  if (!(v & 2048)) { osdElDefault(id, x, y); return; }
  x = v & 63;
  y = (v >> 6) & 31;
  if (x > osdCols - OSD_EL_W[id]) x = osdCols - OSD_EL_W[id];   // keep the box inside the grid (grid switched)
  if (x < 0) x = 0;
  if (y > osdRows - 1) y = osdRows - 1;
}
// Write the text of an element into its box (dy: rows below the box, for "DEMO" under the warnings)
static void osdPutRaw(int id, int dy, const char* s) {
  int x, y;
  osdElPos(id, x, y);
  int len = (int)strlen(s), w = OSD_EL_W[id];
  if (OSD_EL_AL[id] == 1) x += (w - len) / 2;
  else if (OSD_EL_AL[id] == 2) x += w - len;
  if (x < 0) x = 0;
  osdText(x, y + dy, s);
}
static void osdPut(int id, const char* s) { if (osdElOn(id)) osdPutRaw(id, 0, s); }

// Heading in degrees clockwise from north: IMU yaw plus an offset learned from the GPS course (no compass)
static void osdHeadingLearn() {
  float imu = -yaw_deg;                                  // yaw_deg is counter-clockwise
  if (gpsEn < 0.5f || gps.fix < 3 || gps.spd < 5.0f || (uint32_t)(millis() - gps.lastMs) > 1000) return;
  float off = gps.crs - imu;
  if (!osdHdgOk) { osdHdgOff = off; osdHdgOk = true; return; }
  float d = fmodf(off - osdHdgOff + 540.0f, 360.0f) - 180.0f;
  osdHdgOff += d * 0.1f;                                 // called every 100 ms: time constant about 1 s
  osdHdgOff = fmodf(osdHdgOff + 360.0f, 360.0f);
}

// Estimated charge in percent from the cell voltage (LiPo / Li-ion HV-free curve, resting voltage). Under load
// the voltage sags, so while armed the value only goes down (it starts again at the next arming).
static float osdPctFromCell(float cv) { return batPctFromCell(cv); }
static int osdBatPct() {
  if (batRemPct() >= 0.0f) return (int)lroundf(batRemPct());   // since v0.43: from the used mAh
  float p = osdPctFromCell(batCellV());
  if (!armed) osdPctHold = -1.0f;
  else if (osdPctHold >= 0.0f && p > osdPctHold) p = osdPctHold;
  else osdPctHold = p;
  return (int)lroundf(p);
}

// ELRS / CRSF uplink transmit power (link statistics, enum of the CRSF protocol) in mW, -1 = unknown
static int osdTxPowerMw() {
  static const int16_t MW[] = {0, 10, 25, 100, 500, 1000, 2000, 250, 50};
  if (rxProto < 0.5f || !crsfLsMs || (uint32_t)(millis() - crsfLsMs) > 1000 || crsfTxPow > 8) return -1;
  return MW[crsfTxPow];
}

// Latitude / longitude (degrees * 1e7) as text with exactly 5 decimals, rounded
static void osdDeg5(char* o, size_t n, int32_t v) {
  uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);
  uint32_t u = (a + 50) / 100;                           // units of 1e-5 degree
  snprintf(o, n, "%s%lu.%05lu", v < 0 ? "-" : "", (unsigned long)(u / 100000), (unsigned long)(u % 100000));
}

// Demo mode (command "osddemo 1"): simulated values for everything that needs GPS, voltage divider or receiver.
// They change slowly so the layout can be checked with moving numbers: 2-minute battery cycle from 4.15 V down to
// 3.40 V per cell (with the low battery warning at the end), LQ drop every 30 s, transition cycle every 20 s,
// home arrow turning once per 24 s. Roll, pitch and heading stay real (IMU).
static void osdDemoVals(OsdDemoVals& d) {
  float s = (float)(uint32_t)(millis() - osdDemoT0) * 0.001f;
  d.sats = 14 + (int)lroundf(2.0f * sinf(s * 0.2f));
  d.lat = 393284700 + (int32_t)(3000.0f * sinf(s * 0.05f));        // 39.32847 N, 9.14594 E, moving a little
  d.lon =  91459400 + (int32_t)(4000.0f * cosf(s * 0.05f));
  d.spd = (45.0f + 15.0f * sinf(s * 0.3f)) / 3.6f;                   // m/s (shown as 30..60 km/h)
  d.alt = 60.0f + 25.0f * sinf(s * 0.13f);                           // m above home
  d.dist = 300.0f + 200.0f * sinf(s * 0.09f);                        // m to home
  d.brg = fmodf(s * 15.0f, 360.0f);                                  // home relative to the heading, clockwise
  d.cells = 4;
  d.cell = 4.15f - 0.75f * fmodf(s, 120.0f) / 120.0f;
  d.vbat = d.cell * (float)d.cells;
  d.batLow = d.cell < 3.50f;
  d.cur = 18.0f + 12.0f * sinf(s * 0.4f);                           // A (since v0.43)
  d.mah = 1300.0f * fmodf(s, 120.0f) / 120.0f;                       // mAh, same 2-minute cycle as the voltage
  d.lq = fmodf(s, 30.0f) < 4.0f ? 42 : 97 + (int)lroundf(2.0f * sinf(s));
  d.mw = 250;
  float t = fmodf(s, 20.0f) / 20.0f;                                 // hover 30 %, transition, forward 30 %, back
  d.tr = t < 0.3f ? 0.0f : t < 0.5f ? (t - 0.3f) / 0.2f : t < 0.8f ? 1.0f : 1.0f - (t - 0.8f) / 0.2f;
  d.ft = (int)s;
}

// OSD switch (osd_ch, channel 6..16; 0 = no switch, always on): low = OSD on, high = OSD hidden.
// Without radio link the full OSD is always shown (position for finding the model).
static bool osdHidden() {
  int ch = (int)(osdCh + 0.5f);
  if (ch < 6 || ch > 16 || !rcLinkOk()) return false;
  return rc[ch - 1] > 1500;
}

// Build one screen into osdOut, in three parts on consecutive loops (keeps each loop short). Part 2 ends with
// "draw"; then osdUpdate sends the whole screen at once. Grid HD 50 x 18 (columns 0..49, rows 0..17).
//   row 0    satellites (left)  LAT / LON (centre)  flight time (right)
//   row 1    ELRS power (left)  heading (centre)
//   row 2    ELRS LQ (left)
//   rows 6-8 cell count and battery voltage, cell voltage, charge in % (left); row 8: speed (column 11), height (column 36)
//   row 11   warnings (centre), row 12 "DEMO" in the OSD demo
//   rows 13-14  roll / pitch (left); rows 14-15 flight mode / transition (centre)
//   row 17   arrow to home and distance (centre)
// FHD 60 x 22 (osd_res = 1): smaller characters; the middle block moves 2 rows down, the lower block 4 rows,
// the right-hand elements stay at the right edge.
// These are the standard positions. Every element can be moved or hidden with its parameter osd_<name>_pos
// (tab "OSD" in the configurator), see osdPos and osdElDefault.
// All OSD texts are English (also with lang = 0); the Betaflight font has no umlauts anyway.
// ---- Artificial horizon (since v0.39) ----
// A line of dots (ArduPilot font: 0x80..0x88 = dot in 9 heights, 0xCA..0xCF = dot in 6 positions across for steep
// lines) or, with the Betaflight font, a dashed line (every 3rd column, 0x80..0x88 = bar in 9 heights), around
// the centre mark (element OE_AH, 3 characters). It follows the attitude of the control frame like roll / pitch
// (tailsitter: the hover frame in hover, the airplane frame in forward flight). 1 row = 5 degrees of pitch.
// Drawn first, so every other element covers it. osd_ah_mode: 0 = always, 1 = hover only, 2 = forward only.
static void osdHorizon() {
  if (!osdElOn(OE_AH) || !calibOK) return;
  const int m = (int)(osdAhMode + 0.5f);
  const bool fwd = vtolOn && (planeMode || trPos > 0.5f);
  if ((m == 1 && fwd) || (m == 2 && !fwd)) return;
  int x0, y0;
  osdElPos(OE_AH, x0, y0);
  const int cx = x0 + 1, hw = osdCols / 6, hh = 5;           // half width (columns) and height (rows) of the area
  const bool ar = osdArdu();
  const float ratio = 24.0f / 36.0f;                         // cell width / cell height of the HD font
  const float rr = constrain(roll_deg, -89.0f, 89.0f) * DEG2RAD;
  const float pr = constrain(-pitch_deg, -25.0f, 25.0f) / 5.0f;   // rows the line moves down with the nose up
  const float t = tanf(rr);                                  // line: y = pr - x * ratio * t (x, y in cells from the centre)
  char s[2] = {0, 0};
  if (fabsf(t * ratio) <= 1.0f || !ar) {                     // flat: one dot per column (Betaflight: every 3rd)
    for (int dx = -hw; dx <= hw; dx++) {
      if (!ar && ((dx % 3) + 3) % 3 != 0) continue;
      float fy = pr - dx * ratio * t + 0.5f;
      int iy = (int)floorf(fy);
      if (iy < -hh || iy > hh || (iy == 0 && dx >= -1 && dx <= 1)) continue;
      int k = (int)((fy - iy) * 9.0f);
      s[0] = (char)(0x80 + (k > 8 ? 8 : k));
      osdText(cx + dx, y0 + iy, s);
    }
  } else {                                                   // steep (ArduPilot font): one dot per row
    for (int dy = -hh; dy <= hh; dy++) {
      float fx = (pr - dy) / (ratio * t) + 0.5f;
      int ix = (int)floorf(fx);
      if (ix < -hw || ix > hw || (dy == 0 && ix >= -1 && ix <= 1)) continue;
      int k = (int)((fx - ix) * 6.0f);
      s[0] = (char)(0xCA + (k > 5 ? 5 : k));
      osdText(cx + ix, y0 + dy, s);
    }
  }
  char c[4] = {(char)(ar ? 0x26 : 0x72), (char)(ar ? 0x7E : 0x73), (char)(ar ? 0x27 : 0x74), 0};   // centre mark
  osdText(x0, y0, c);
}
#else
// ESP32 #2 draws the OSD (MSP DisplayPort, grid, fonts, demo values, statistics page) from the data block LinkTel
// that the FC sends over the link at 20 Hz. The FC keeps the OSD parameters (osd_*), the demo switch (osddemo, ends
// at arming and after 10 minutes) and the 30 s statistics page after a flight (osdstats), and passes everything on.
#endif

// ---- Flight statistics on the OSD (since v0.39) ----
// After disarming (flight of at least 5 s) the OSD shows the statistics for 30 s instead of the elements: enough
// time to restart the recording of the DJI goggles (they stop at disarming) and read it. Ends at arming.
// The values are those of the statistics since power-on (one battery), like the PDF report; the flight time is
// that of the last flight. "osdstats" shows the page as a preview (simulated values without a flight / in the demo).
const uint32_t OSD_STATS_MS = 30000;
static void osdStatsOnDisarm() {
  if (!osdOn || lastFlightS < 5.0f) return;
  osdStatsT0 = millis() | 1;
  osdStatsDemo = false;
}
static bool osdStatsActive() {
  if (!osdStatsT0) return false;
  if (armed || !osdOn || (uint32_t)(millis() - osdStatsT0) > OSD_STATS_MS) { osdStatsT0 = 0; return false; }
  return true;
}
#if WOVFC_TEENSY
static char osdSL[16][28];                               // lines of the statistics page (label left, value right)
static int  osdSN = 0;
static void osdStatsAdd(const char* label, const char* val) {
  if (osdSN < 16) { snprintf(osdSL[osdSN], sizeof(osdSL[0]), "%-12s%12s", label, val); osdSN++; }
}
static void osdStatsPage() {
  const bool d = osdStatsDemo;
  char v[16];
  osdSN = 0;
  int ft = (int)(d ? 252.0f : lastFlightS);
  snprintf(v, sizeof(v), "%02d:%02d", ft / 60, ft % 60);  osdStatsAdd("FLIGHT TIME", v);
  if (!d && flStat.armCount > 1) {
    int t = (int)flStat.armedS;
    snprintf(v, sizeof(v), "%luX %02d:%02d", (unsigned long)flStat.armCount, t / 60, t % 60);
    osdStatsAdd("ARMED", v);
  }
  if (d || flStat.gSeen) {
    snprintf(v, sizeof(v), "%d KM/H", (int)lroundf((d ? 17.2f : flStat.gSpdMax) * 3.6f));   osdStatsAdd("MAX SPEED", v);
    snprintf(v, sizeof(v), "%d M", (int)lroundf(d ? 85.0f : flStat.gAltMax));               osdStatsAdd("MAX ALTITUDE", v);
    float md = d ? 480.0f : flStat.gDistMax, pa = d ? 3240.0f : flStat.gPath;
    if (md >= 1000.0f) snprintf(v, sizeof(v), "%.2f KM", md / 1000.0f); else snprintf(v, sizeof(v), "%d M", (int)lroundf(md));
    osdStatsAdd("MAX DISTANCE", v);
    if (pa >= 1000.0f) snprintf(v, sizeof(v), "%.2f KM", pa / 1000.0f); else snprintf(v, sizeof(v), "%d M", (int)lroundf(pa));
    osdStatsAdd("DISTANCE", v);
  }
  if (d || flStat.cellMin > 0) { snprintf(v, sizeof(v), "%.2f V", d ? 3.52f : flStat.cellMin); osdStatsAdd("MIN CELL", v); }
  if (d || flStat.vMin > 0)    { snprintf(v, sizeof(v), "%.1f V", d ? 14.1f : flStat.vMin);    osdStatsAdd("MIN BATTERY", v); }
  if (d || flStat.curS > 0) {                                    // since v0.43: current sensor
    snprintf(v, sizeof(v), "%d MAH", (int)lroundf(d ? 1180.0f : flStat.mahArm));            osdStatsAdd("USED", v);
    snprintf(v, sizeof(v), "%.1f A", d ? 42.5f : flStat.curMax);                             osdStatsAdd("MAX CURRENT", v);
  }
  if (d || flStat.lsSeen) {
    snprintf(v, sizeof(v), "%d %%", d ? 42 : (int)flStat.lqMin);                            osdStatsAdd("MIN LQ", v);
    snprintf(v, sizeof(v), "%d DBM", d ? -98 : (int)flStat.rssiMin);                        osdStatsAdd("MIN RSSI", v);
  }
  if (d || flStat.accMax > 0) { snprintf(v, sizeof(v), "%.1f G", d ? 3.7f : flStat.accMax); osdStatsAdd("MAX G", v); }
  if (!d && flStat.linkLoss) { snprintf(v, sizeof(v), "%lu", (unsigned long)flStat.linkLoss); osdStatsAdd("LINK LOSS", v); }

  const int x = (osdCols - 24) / 2, h = osdSN + 2 + (d ? 2 : 0);   // title + blank line (+ blank + "DEMO")
  int y = (osdRows - h) / 2;
  if (y < 0) y = 0;
  osdText((osdCols - 12) / 2, y, "FLIGHT STATS");
  for (int i = 0; i < osdSN; i++) osdText(x, y + 2 + i, osdSL[i]);
  if (d) osdText((osdCols - 4) / 2, y + 3 + osdSN, "DEMO");
}

static void osdRender(uint8_t part) {
  const uint32_t ms = osdFrameMs;
  const bool blinkOn = (ms / 400) % 2 == 0;
  const bool demo = osdDemo;                             // demo: simulated values, every element shown
  OsdDemoVals dv = {};
  if (demo) osdDemoVals(dv);
  const bool fix = demo || (gpsEn > 0.5f && gps.fix >= 3 && (uint32_t)(ms - gps.lastMs) < 2000);
  const bool show = demo || !osdHidden();                // hidden by the switch: only the low battery warning stays
  const bool stats = osdStatsActive();                   // flight statistics after disarming (whole screen)
  const bool bLow = demo ? dv.batLow : batLow;
  const float hdgOff = osdHdgOk ? osdHdgOff : 0.0f;      // demo without GPS course: IMU yaw only
  char b[48], la[16], lo[16];
  uint8_t hb[3];
  if (part == 0) {
    osdOutN = 0;
    hb[0] = 0; osdDp(hb, 1);                             // heartbeat: keeps the OSD of the air unit active
    if (osdOptMs == 0 || (uint32_t)(ms - osdOptMs) >= 2000) {   // options: font 0, HD 50 x 18 (repeated: the air unit may start later)
      osdOptMs = ms ? ms : 1;
      hb[0] = 5; hb[1] = 0; hb[2] = osdCols >= 60 ? 3 : 1;   // resolution: 1 = HD 50 x 18, 3 = FHD 60 x 22 (as ArduPilot)
      osdDp(hb, 3);
      osdFull = true;                                    // msp-osd empties its screen on the options: same frame
    }                                                    // clears and writes everything (no visible rebuild)
    memset(osdScr, ' ', sizeof(osdScr));                 // compose the new screen (sent in part 2 by osdFlush)
    if (stats) { osdStatsPage(); return; }               // flight statistics instead of the elements
    if (!show) return;
    osdHorizon();                                        // first: all other elements are written over it

    // satellites, LAT / LON (last known position blinks without a fix), heading
    if (gpsEn > 0.5f || demo) {
      int32_t pLat = demo ? dv.lat : gps.lat, pLon = demo ? dv.lon : gps.lon;
      snprintf(b, sizeof(b), "%c%c%d", OSY_SAT_L, OSY_SAT_R, demo ? dv.sats : gps.sats);
      if (fix || blinkOn) osdPut(OE_SATS, b);
      if (pLat != 0 || pLon != 0) {
        osdDeg5(la, sizeof(la), pLat);
        osdDeg5(lo, sizeof(lo), pLon);
        snprintf(b, sizeof(b), "%c%s  %c%s", OSY_LAT, la, OSY_LON, lo);
      } else {
        snprintf(b, sizeof(b), "%c---  %c---", OSY_LAT, OSY_LON);
      }
      if (fix || blinkOn) osdPut(OE_LATLON, b);
    }
    if (osdHdgOk || demo) snprintf(b, sizeof(b), "HDG %03d", (int)fmodf(-yaw_deg + hdgOff + 720.5f, 360.0f));
    else snprintf(b, sizeof(b), "HDG ---");
    osdPut(OE_HDG, b);

    // flight time (this flight; when disarmed the last one)
    int ft = demo ? dv.ft : (int)(armed ? flStat.armedS - reportArmedAt : lastFlightS);
    if (ft < 0) ft = 0;
    if (ft > 5999) ft = 5999;
    snprintf(b, sizeof(b), "%c%02d:%02d", OSY_FLY_M, ft / 60, ft % 60);
    osdPut(OE_TIME, b);

    // ELRS transmit power and link quality (CRSF link statistics)
    if (rxProto > 0.5f || demo) {
      int mw = demo ? dv.mw : osdTxPowerMw();
      if (mw >= 0) { snprintf(b, sizeof(b), "%d MW", mw); osdPut(OE_MW, b); }
      bool ls = demo || (crsfLsMs && (uint32_t)(ms - crsfLsMs) < 1000);
      int lq = demo ? dv.lq : crsfLq;
      if (ls) snprintf(b, sizeof(b), "LQ %d%%", lq);
      else snprintf(b, sizeof(b), "LQ ---");
      if (!ls || lq >= 50 || blinkOn) osdPut(OE_LQ, b);
    }

  } else if (part == 1) {
    if (stats) return;
    if (!show) {
      if (bLow && blinkOn) osdPut(OE_WARN, "LOW BATTERY");
      return;
    }
    // battery: voltage, cell voltage with a charge symbol, estimated charge
    if (demo || batPresent()) {
      int nc = demo ? dv.cells : batCellCount();          // total voltage with the cell count, no symbol
      if (nc > 0) snprintf(b, sizeof(b), "%dS %.1fV", nc, demo ? dv.vbat : vbat);   // (0x97 is a skull in the HD fonts)
      else snprintf(b, sizeof(b), "%.1fV", vbat);
      osdPut(OE_VBAT, b);
      if (demo || batCellCount() > 0) {
        int pct = demo ? (int)lroundf(osdPctFromCell(dv.cell)) : osdBatPct();
        int lvl = (100 - pct + 8) / 17;                  // 0 = full .. 6 = empty
        if (lvl > 6) lvl = 6;
        snprintf(b, sizeof(b), "%c%.2fV", OSY_BATT_FULL + lvl, demo ? dv.cell : batCellV());
        if (!bLow || blinkOn) osdPut(OE_CELL, b);
        snprintf(b, sizeof(b), "BATT %d%%", pct);
        if (!bLow || blinkOn) osdPut(OE_BATT, b);
      }
    }
    // current and used capacity (since v0.43, only with current sensor)
    if (demo || curOn()) {
      snprintf(b, sizeof(b), "%.1fA", demo ? dv.cur : (curA > 0.0f ? curA : 0.0f));
      osdPut(OE_CURR, b);
      snprintf(b, sizeof(b), "%dMAH", (int)lroundf(demo ? dv.mah : batMah));
      osdPut(OE_MAH, b);
    }
    // ground speed and height above home
    if (gpsEn > 0.5f || demo) {
      if (fix) snprintf(b, sizeof(b), "%c%d%c", OSY_SPEED, (int)lroundf((demo ? dv.spd : gps.spd) * 3.6f), OSY_KPH);
      else snprintf(b, sizeof(b), "%c---%c", OSY_SPEED, OSY_KPH);
      osdPut(OE_SPEED, b);
      if (demo) osdAltStr(b, sizeof(b), (int)lroundf(dv.alt), true);
      else osdAltStr(b, sizeof(b), (int)lroundf(gps.altM - homeAlt), fix && homeSet);
      osdPut(OE_ALT, b);
    }
    // warnings (most important first), blinking
    const char* w = nullptr;
    bool blink = true;
    if (!calibOK) w = "IMU ERROR";
    else if (!demo && !rcLinkOk()) w = "FAILSAFE";
    else if (bLow) w = "LOW BATTERY";
    else if (!demo && !armed && armBlocked) w = "ARMING BLOCKED";
    else if (!armed) { w = "DISARMED"; blink = false; }
    if (w && (!blink || blinkOn)) osdPut(OE_WARN, w);
    if (demo) osdPutRaw(OE_WARN, 1, "DEMO");                  // always visible (below the warnings): these are not real values

  } else {
    if (stats || !show) { osdFlush(); return; }          // statistics page / only the low battery warning (or nothing)
    // roll / pitch in degrees, flight mode and transition
    if (calibOK) {
      osdAngleStr(b, sizeof(b), (int)lroundf(roll_deg), true);
      osdPut(OE_ROLL, b);
      osdAngleStr(b, sizeof(b), (int)lroundf(-pitch_deg), false);   // positive = nose up
      osdPut(OE_PITCH, b);
    }
    osdPut(OE_MODE, angleMode ? "ANGLE" : "RATE");
    if (demo || (vtolOn && !planeMode)) {
      float tp = demo ? dv.tr : trPos;
      if (tp < 0.02f) snprintf(b, sizeof(b), "%s", "HOVER");
      else if (tp > 0.98f) snprintf(b, sizeof(b), "%s", "FORWARD");
      else snprintf(b, sizeof(b), "TRANS %d%%", (int)lroundf(tp * 100.0f));
      osdPut(OE_TRANS, b);
    }
    // arrow to home and distance
    if (demo) {
      int h = (int)(fmodf(dv.brg + 11.25f, 360.0f) / 22.5f) % 16;     // 0 = straight ahead, clockwise
      snprintf(b, sizeof(b), "%c%c%d%c", osdArrow(h), OSY_HOMEFLAG, (int)lroundf(dv.dist), OSY_M);
      osdPut(OE_HOME, b);
    } else if (gpsEn > 0.5f) {
      if (fix && homeSet) {
        float e, n;
        gpsOffset(gps.lat, gps.lon, homeLat, homeLon, e, n);          // home relative to the vehicle
        float dist = sqrtf(e * e + n * n);
        char arrow = ' ';
        if (osdHdgOk && dist >= 2.0f) {
          float rel = atan2f(e, n) * RAD2DEG - (-yaw_deg + osdHdgOff);   // bearing to home minus heading
          rel = fmodf(fmodf(rel, 360.0f) + 360.0f + 11.25f, 360.0f);
          int h = (int)(rel / 22.5f) % 16;                 // 0 = straight ahead, clockwise
          arrow = osdArrow(h);
        }
        int d = (int)lroundf(dist);
        if (d > 99999) d = 99999;
        snprintf(b, sizeof(b), "%c%c%d%c", arrow, OSY_HOMEFLAG, d, OSY_M);
      } else {
        snprintf(b, sizeof(b), " %c---%c", OSY_HOMEFLAG, OSY_M);
      }
      osdPut(OE_HOME, b);
    }
    osdFlush();                                          // changes to the video transmitter, then draw
  }
}

// Answers to the requests of the air unit (Betaflight 4.4 formats). Unknown commands get an error reply.
static void osdHandleReq(uint8_t cmd) {
  uint8_t p[48];
  uint8_t k = 0;
  memset(p, 0, sizeof(p));
  const bool demo = osdDemo;                             // demo: the same simulated values as on the screen
  OsdDemoVals dv = {};
  if (demo) osdDemoVals(dv);
  switch (cmd) {
    case 1:   p[0] = 0; p[1] = 1; p[2] = 44; k = 3; break;                 // MSP_API_VERSION 1.44
    case 2:   memcpy(p, osdArdu() ? "ARDU" : "BTFL", 4); k = 4; break;      // MSP_FC_VARIANT: selects the font
    case 3:   p[0] = 4; p[1] = osdArdu() ? 5 : 4; p[2] = 0; k = 3; break;   // MSP_FC_VERSION 4.4.0 / 4.5.0
    case 10: {                                                              // MSP_NAME
      size_t l = strlen(droneName);
      if (l > 16) l = 16;
      memcpy(p, droneName, l); k = (uint8_t)l; break;
    }
    case 101: case 150: {                                                   // MSP_STATUS / MSP_STATUS_EX
      osdLe16(p, (int32_t)LOOP_US);
      osdLe16(p + 2, 0);
      osdLe16(p + 4, 0x21 | (demo || (gpsEn > 0.5f && gps.fix >= 2) ? 0x08 : 0));   // gyro, acc, GPS
      osdLe32(p + 6, armed ? 1 : 0);                                        // flight mode flags, bit 0 = ARM
      p[10] = 0;                                                            // PID profile
      osdLe16(p + 11, 0);                                                   // system load
      if (cmd == 150) { p[13] = 1; p[14] = 0; } else osdLe16(p + 13, 0);
      p[15] = 0;                                                            // no further flight mode flag bytes
      p[16] = 0; osdLe32(p + 17, armBlocked && !armed ? 1 : 0);             // arming disable flags
      p[21] = 0;                                                            // no reboot required
      k = 22; break;
    }
    case 105: {                                                             // MSP_RC: roll, pitch, yaw, throttle, AUX
      static const uint8_t ord[16] = {0, 1, 3, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
      for (int i = 0; i < 16; i++) osdLe16(p + 2 * i, rc[ord[i]]);
      k = 32; break;
    }
    case 106: {                                                             // MSP_RAW_GPS
      if (demo) {
        p[0] = 2; p[1] = (uint8_t)dv.sats;
        osdLe32(p + 2, dv.lat); osdLe32(p + 6, dv.lon);
        osdLe16(p + 10, (int32_t)lroundf(dv.alt + 200.0f));
        osdLe16(p + 12, (int32_t)lroundf(dv.spd * 100.0f));
        osdLe16(p + 14, (int32_t)lroundf(fmodf(-yaw_deg + 720.0f, 360.0f) * 10.0f));
        osdLe16(p + 16, 90);
        k = 18; break;
      }
      p[0] = gps.fix >= 3 ? 2 : (gps.fix == 2 ? 1 : 0); p[1] = gps.sats;
      osdLe32(p + 2, gps.lat); osdLe32(p + 6, gps.lon);
      osdLe16(p + 10, (int32_t)lroundf(gps.altM));
      osdLe16(p + 12, (int32_t)lroundf(gps.spd * 100.0f));
      osdLe16(p + 14, (int32_t)lroundf(fmodf(gps.crs + 360.0f, 360.0f) * 10.0f));
      osdLe16(p + 16, (int32_t)lroundf(gps.hdop * 100.0f));
      k = 18; break;
    }
    case 107: {                                                             // MSP_COMP_GPS: distance, direction to home
      float e = 0, n = 0;
      if (demo) {
        osdLe16(p, (int32_t)lroundf(dv.dist));
        osdLe16(p + 2, (int32_t)lroundf(fmodf(dv.brg - yaw_deg + 720.0f, 360.0f)));
        p[4] = 1; k = 5; break;
      }
      if (homeSet) gpsOffset(gps.lat, gps.lon, homeLat, homeLon, e, n);
      osdLe16(p, (int32_t)lroundf(sqrtf(e * e + n * n)));
      osdLe16(p + 2, (int32_t)lroundf(fmodf(atan2f(e, n) * RAD2DEG + 360.0f, 360.0f)));
      p[4] = 1; k = 5; break;
    }
    case 108: {                                                             // MSP_ATTITUDE: 0.1 deg, pitch + = nose up
      osdLe16(p, (int32_t)lroundf(roll_deg * 10.0f));
      osdLe16(p + 2, (int32_t)lroundf(-pitch_deg * 10.0f));
      osdLe16(p + 4, (int32_t)lroundf(fmodf(-yaw_deg + (osdHdgOk ? osdHdgOff : 0.0f) + 720.0f, 360.0f)));
      k = 6; break;
    }
    case 109: {                                                             // MSP_ALTITUDE: cm, cm/s
      if (demo) { osdLe32(p, (int32_t)lroundf(dv.alt * 100.0f)); osdLe16(p + 4, 0); k = 6; break; }
      osdLe32(p, homeSet ? (int32_t)lroundf((gps.altM - homeAlt) * 100.0f) : 0);
      osdLe16(p + 4, (int32_t)lroundf(-gps.velD * 100.0f));
      k = 6; break;
    }
    case 110: {                                                             // MSP_ANALOG
      float v = demo ? dv.vbat : (batPresent() ? vbat : 0.0f);
      float ca = demo ? dv.cur : (curOn() && curA > 0.0f ? curA : 0.0f), mah = demo ? dv.mah : (curOn() ? batMah : 0.0f);
      p[0] = (uint8_t)(v * 10.0f > 255.0f ? 255 : (int)lroundf(v * 10.0f));
      osdLe16(p + 1, (int32_t)lroundf(mah > 65535.0f ? 65535.0f : mah));   // mAh drawn (since v0.43)
      if (demo) osdLe16(p + 3, dv.lq * 1023 / 100);
      else osdLe16(p + 3, rcLinkOk() ? (crsfLq > 0 ? crsfLq * 1023 / 100 : 1023) : 0);
      osdLe16(p + 5, (int32_t)lroundf(ca * 100.0f > 32767.0f ? 32767.0f : ca * 100.0f));   // 0.01 A
      osdLe16(p + 7, (int32_t)lroundf(v * 100.0f));
      k = 9; break;
    }
    case 130: {                                                             // MSP_BATTERY_STATE
      float v = demo ? dv.vbat : (batPresent() ? vbat : 0.0f);
      float ca = demo ? dv.cur : (curOn() && curA > 0.0f ? curA : 0.0f), mah = demo ? dv.mah : (curOn() ? batMah : 0.0f);
      p[0] = (uint8_t)(demo ? dv.cells : batCellCount());
      osdLe16(p + 1, (int32_t)lroundf(demo ? 1300.0f : batCapacity));         // capacity (mAh)
      p[3] = (uint8_t)(v * 10.0f > 255.0f ? 255 : (int)lroundf(v * 10.0f));
      osdLe16(p + 4, (int32_t)lroundf(mah > 65535.0f ? 65535.0f : mah));
      osdLe16(p + 6, (int32_t)lroundf(ca * 100.0f > 32767.0f ? 32767.0f : ca * 100.0f));
      p[8] = (demo ? dv.batLow : batLow) ? 1 : 0;
      osdLe16(p + 9, (int32_t)lroundf(v * 100.0f));
      k = 11; break;
    }
    case 189: k = 0; break;                                                 // MSP_SET_OSD_CANVAS: acknowledged
    default:
      osdReply('!', cmd, p, 0);                                             // unknown: error reply
      return;
  }
  osdReply('>', cmd, p, k);
}

// MSP v1 request parser ("$M<" size cmd payload checksum)
static void osdParse(uint8_t c) {
  switch (osdPState) {
    case 0: if (c == '$') osdPState = 1; break;
    case 1: osdPState = c == 'M' ? 2 : 0; break;
    case 2: osdPState = c == '<' ? 3 : 0; break;
    case 3: osdPSize = c; osdPCrc = c; osdPIdx = 0; osdPState = c <= sizeof(osdPBuf) ? 4 : 0; break;
    case 4: osdPCmd = c; osdPCrc ^= c; osdPState = osdPSize ? 5 : 6; break;
    case 5: osdPBuf[osdPIdx++] = c; osdPCrc ^= c; if (osdPIdx >= osdPSize) osdPState = 6; break;
    default:
      if (c == osdPCrc) { osdReqCount++; osdLastReqMs = millis(); osdHandleReq(osdPCmd); }
      osdPState = 0;
      break;
  }
}

// Switch the OSD port on or off (parameter osd_en, hook HK_OSD)
#else

// Switch the OSD on or off (parameter osd_en, hook HK_OSD); grid from osd_res
#endif
static void osdBegin() {
#if WOVFC_TEENSY
  osdOptMs = 0;
  osdOutN = 0;
  osdFull = true;                                        // clear and send everything (grid may have changed)
  osdSymbols();                                          // symbol codes of the chosen font (osd_font)
  osdStage = 0;
  osdReady = false;
  osdPState = 0;
#endif
  bool on = osdEn > 0.5f;
  if (!on) osdDemo = false;
  bool fhd = osdRes > 0.5f;
  if (on && osdOn && fhd != (osdCols >= 60)) logAll("I,OSD grid %s\n", fhd ? "60x22" : "50x18");
  osdCols = fhd ? 60 : 50;
  osdRows = fhd ? 22 : 18;
#if WOVFC_TEENSY
  if (on && !osdOn) {
    OSD_SERIAL.addMemoryForWrite(osdTxBuf, sizeof(osdTxBuf));
    OSD_SERIAL.addMemoryForRead(osdRxBuf, sizeof(osdRxBuf));
    OSD_SERIAL.begin(OSD_BAUD);
    logAll("I,OSD: MSP DisplayPort on Serial7 (TX7 = pad 29, RX7 = pad 28), %dx%d\n", osdCols, osdRows);
  } else if (!on && osdOn) {
    OSD_SERIAL.end();
    logAll("I,OSD off\n");
  }
#else
  if (on && !osdOn) logAll("I,OSD on: output via ESP32 #2 (MSP DisplayPort), %dx%d\n", osdCols, osdRows);
  else if (!on && osdOn) logAll("I,OSD off\n");
#endif
  osdOn = on;
}

#if WOVFC_TEENSY
// Called every loop: requests, one screen every 100 ms, sent only when it fits into the transmit buffer
#else
// Called every loop: only the timers (the picture is made by ESP32 #2)
#endif
static void osdUpdate() {
#if WOVFC_TEENSY
  if (!osdOn) return;
#endif
  if (osdDemo && (uint32_t)(millis() - osdDemoT0) > 600000UL) {    // demo ends by itself after 10 minutes
    osdDemo = false;
    logAll("I,OSD demo ended (10 minutes)\n");
  }
#if WOVFC_TEENSY
  int n = OSD_SERIAL.available();
  if (n > 64) n = 64;
  while (n-- > 0) osdParse((uint8_t)OSD_SERIAL.read());
  uint32_t ms = millis();
  if ((uint32_t)(ms - osdRateMs) >= 1000) { osdReqRate = osdReqCount - osdRateBase; osdRateBase = osdReqCount; osdRateMs = ms; }
  if (osdStage > 0) {                                    // parts 1 and 2 of the screen
    osdRender(osdStage);
    osdStage = osdStage >= 2 ? 0 : osdStage + 1;
    if (osdStage > 0) return;
    osdReady = true;
  } else if (!osdReady && (uint32_t)(ms - osdFrameMs) >= 100) {
    osdFrameMs = ms;
    osdHeadingLearn();
    osdRender(0);
    osdStage = 1;
    return;
  }
#else
  osdStatsActive();
}

// Data block for ESP32 #2 (layout: struct LinkTel, section 3b)
static void linkTelFill(LinkTel& t) {
  static_assert(OE_COUNT == 20, "LinkTel.osdPos / osdPos2 must match OE_COUNT");
  static_assert(sizeof(LinkTel) == 288, "LinkTel must be 288 bytes (LINK_TEL_VER 2)");
  memset(&t, 0, sizeof(t));
  const uint32_t ms = millis();
  t.ver = LINK_TEL_VER;
  t.lang = langSel > 0.5f ? 1 : 0;
  uint16_t f = 0;
  if (armed) f |= TF_ARMED;
  if (rcLinkOk()) f |= TF_LINK;
  if (angleMode) f |= TF_ANGLE;
  if (vtolOn) f |= TF_VTOL;
  if (planeMode) f |= TF_PLANE;
  if (calibOK) f |= TF_CALIB;
  if (imuError) f |= TF_IMUERR;
  if (armBlocked) f |= TF_ARMBLK;
  if (batLow) f |= TF_BATLOW;
  if (homeSet) f |= TF_HOME;
  if (airActive) f |= TF_AIR;
  if (gpsEn > 0.5f) f |= TF_GPSEN;
  if (rxProto > 0.5f) f |= TF_CRSF;
  if (osdDemo) f |= TF_OSDDEMO;
  if (osdStatsT0 && !armed && osdOn && (uint32_t)(ms - osdStatsT0) <= OSD_STATS_MS) f |= TF_OSDSTATS;
  if (osdStatsDemo) f |= TF_STATSDEMO;
  t.flags = f;
  t.ms = ms;
  t.roll = roll_deg; t.pitch = pitch_deg; t.yaw = yaw_deg; t.pitchBody = pitchBody;
  t.trPos = trPos; t.trAngle = trAngle;
  t.vbat = batPresent() ? vbat : 0.0f;
  t.cells = (uint8_t)batCellCount();
  t.ledState = (uint8_t)ledState;
  t.timeSrc = timeSrc;
  memcpy(t.rc, rc, sizeof(t.rc));
  t.gpsFix = gps.fix; t.gpsSats = gps.sats;
  t.gpsAgeMs = gps.lastMs ? (uint16_t)((ms - gps.lastMs) > 65534 ? 65534 : (ms - gps.lastMs)) : 65535;
  t.lat = gps.lat; t.lon = gps.lon;
  t.altM = gps.altM; t.spd = gps.spd; t.crs = gps.crs; t.velD = gps.velD; t.hdop = gps.hdop;
  t.homeLat = homeLat; t.homeLon = homeLon;
  t.homeAlt = homeAlt; t.homeDist = gpsDist; t.homeAltRel = gpsAltRel;
  t.lq = crsfLq; t.txPow = crsfTxPow; t.rssi = crsfRssi;
  t.lsAgeMs = crsfLsMs ? (uint16_t)((ms - crsfLsMs) > 65534 ? 65534 : (ms - crsfLsMs)) : 65535;
  t.flightS = armed ? flStat.armedS - reportArmedAt : 0.0f;
  t.lastFlightS = lastFlightS;
  t.gSpdMax = flStat.gSpdMax; t.gDistMax = flStat.gDistMax; t.gPath = flStat.gPath; t.gAltMax = flStat.gAltMax;
  t.vMin = flStat.vMin; t.cellMin = flStat.cellMin; t.accMax = flStat.accMax;
  t.lqMin = flStat.lqMin; t.lsSeen = flStat.lsSeen; t.gSeen = flStat.gSeen;
  t.rssiMin = flStat.rssiMin;
  t.linkLoss = (uint16_t)(flStat.linkLoss > 65535 ? 65535 : flStat.linkLoss);
  t.armCount = flStat.armCount;
  t.osdEn = osdOn ? 1 : 0;
  t.osdCh = (uint8_t)(osdCh + 0.5f);
  t.osdRes = osdRes > 0.5f ? 1 : 0;
  t.osdFont = osdFont > 0.5f ? 1 : 0;
  t.osdAhMode = (uint8_t)(osdAhMode + 0.5f);
  for (int i = 0; i < 18; i++) t.osdPos[i] = (uint16_t)(osdPos[i] + 0.5f);
  t.osdPos2[0] = (uint16_t)(osdPos[OE_CURR] + 0.5f);
  t.osdPos2[1] = (uint16_t)(osdPos[OE_MAH] + 0.5f);
  t.curA = curOn() ? (curA > 0.0f ? curA : 0.0f) : -1.0f;
  t.mah = batMah;
  t.remPct = batRemPct();
  t.mahArm = flStat.mahArm;
  t.curMax = flStat.curMax;
  t.capacity = (uint16_t)(batCapacity > 65535.0f ? 65535.0f : batCapacity);
  t.epoch = timeNow();
  t.tzMin = (int16_t)tzMin;
  strncpy(t.name, droneName, sizeof(t.name) - 1);
}

// =====================================================================
// 3c. LINK TO ESP32 #2: SPI MASTER (since v0.40, frame layout in section 3b)
// =====================================================================
// SPI2 with DMA. One transaction per control loop at most: started after a rising edge of RDY, finished in the
// background (512 bytes at 8 MHz = 0.5 ms), collected in the next loop. The loop never waits for the SPI.
static spi_device_handle_t linkDev = nullptr;
static uint8_t*  linkTxF = nullptr;              // DMA buffers of the frame
static uint8_t*  linkRxF = nullptr;
static spi_transaction_t linkTr;
static bool      linkBusy = false;
static uint8_t   linkSeq = 0, linkAck = 0;
static int       linkSentCfg = 0, linkSentLog = 0;    // payload of the frame in flight
static bool      linkTelSent = false;
static int32_t   linkCredCfg = 0, linkCredLog = 0;    // what ESP32 #2 can still take
static uint32_t  linkTelMs = 0, linkDoneMs = 0;
static volatile bool linkRdyEdge = false;
static uint16_t  linkCrcTab[256];

static void IRAM_ATTR linkRdyIsr() { linkRdyEdge = true; }

static inline uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline void wr16(uint8_t* p, uint32_t v) { if (v > 65535) v = 65535; p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static uint16_t linkCrc(const uint8_t* d, int n) {        // CRC16-CCITT, poly 0x1021, start 0xFFFF
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) c = (uint16_t)((c << 8) ^ linkCrcTab[((c >> 8) ^ d[i]) & 0xFF]);
  return c;
}

static void linkBegin() {
  for (int i = 0; i < 256; i++) {
    uint16_t c = (uint16_t)(i << 8);
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    linkCrcTab[i] = c;
  }
  pinMode(PIN_LINK_RDY, INPUT_PULLDOWN);          // without ESP32 #2: low = never send
  attachInterrupt(digitalPinToInterrupt(PIN_LINK_RDY), linkRdyIsr, RISING);
  linkTxF = (uint8_t*)heap_caps_calloc(1, LINK_FRAME, MALLOC_CAP_DMA);
  linkRxF = (uint8_t*)heap_caps_calloc(1, LINK_FRAME, MALLOC_CAP_DMA);
  if (!linkTxF || !linkRxF) { logAll("I,ERROR: SPI link: no DMA memory\n"); return; }
  spi_bus_config_t bc;
  memset(&bc, 0, sizeof(bc));
  bc.mosi_io_num = PIN_LINK_MOSI;
  bc.miso_io_num = PIN_LINK_MISO;
  bc.sclk_io_num = PIN_LINK_SCLK;
  bc.quadwp_io_num = -1;
  bc.quadhd_io_num = -1;
  bc.data4_io_num = -1;
  bc.data5_io_num = -1;
  bc.data6_io_num = -1;
  bc.data7_io_num = -1;
  bc.max_transfer_sz = LINK_FRAME;
  esp_err_t e = spi_bus_initialize(SPI2_HOST, &bc, SPI_DMA_CH_AUTO);
  if (e != ESP_OK) { logAll("I,ERROR: SPI link (bus): %s\n", esp_err_to_name(e)); return; }
  spi_device_interface_config_t dc;
  memset(&dc, 0, sizeof(dc));
  dc.mode = 0;
  dc.clock_speed_hz = (int)LINK_SPI_HZ;
  dc.spics_io_num = PIN_LINK_CS;
  dc.queue_size = 1;
  e = spi_bus_add_device(SPI2_HOST, &dc, &linkDev);
  if (e != ESP_OK) { linkDev = nullptr; logAll("I,ERROR: SPI link (device): %s\n", esp_err_to_name(e)); }
}

// Received frame from ESP32 #2: check, command link bytes in, status block, new credits
static void linkParse(uint32_t ms) {
  const uint8_t* f = linkRxF;
  bool ok = f[0] == 'W' && f[1] == 'E' && f[2] == LINK_VER;
  int cl = 0, ll = 0, tl = 0;
  if (ok) {
    cl = rd16(f + 4); ll = rd16(f + 6); tl = rd16(f + 8);
    ok = cl + ll + tl <= LINK_PAYLOAD;
  }
  if (ok) ok = linkCrc(f, LINK_HDR + cl + ll + tl) == rd16(f + LINK_FRAME - 2);
  if (!ok) {
    if (linkUp()) linkErrors++;                    // (before the first good frame: ESP32 #2 not running yet)
    linkCredCfg = linkCredLog = 0;                 // unknown: send nothing until the next good frame
    return;
  }
#endif
#if WOVFC_TEENSY
  if (osdReady && OSD_SERIAL.availableForWrite() >= (int)osdOutN) {
    OSD_SERIAL.write(osdOut, osdOutN);
    osdFrames++;
    osdOutN = 0;
    osdReady = false;
  }
#else
  linkFrames++;
  linkLastOkMs = ms;
  linkAck = f[3];
  if (cl > 0) linkCfg.rxPut(f + LINK_HDR, cl);
  if (tl >= (int)sizeof(LinkEspStat)) memcpy(&linkEsp, f + LINK_HDR + cl + ll, sizeof(LinkEspStat));
  // room reported for the time before this transaction, minus what this transaction carried
  linkCredCfg = (int32_t)rd16(f + 10) - linkSentCfg;
  linkCredLog = (int32_t)rd16(f + 12) - linkSentLog;
  if (linkCredCfg < 0) linkCredCfg = 0;
  if (linkCredLog < 0) linkCredLog = 0;
}

// Next frame to ESP32 #2: OSD data block when due (20 Hz), command link bytes, flight log (rest of the room).
// Order in the frame: cfg bytes, log bytes, data block.
static void linkBuild(uint32_t ms) {
  uint8_t* f = linkTxF;
  int room = LINK_PAYLOAD;
  int tl = ((uint32_t)(ms - linkTelMs) >= LINK_TEL_MS) ? (int)sizeof(LinkTel) : 0;   // OSD data first (fixed rate)
  room -= tl;
  int nc = linkCfg.txPending();
  if (nc > linkCredCfg) nc = linkCredCfg;
  if (nc > room) nc = room;
  room -= nc;
  int nl = linkLog.txPending();
  if (nl > linkCredLog) nl = linkCredLog;
  if (nl > room) nl = room;
  f[0] = 'W'; f[1] = 'F'; f[2] = LINK_VER; f[3] = ++linkSeq;
  wr16(f + 4, nc); wr16(f + 6, nl); wr16(f + 8, tl);
  wr16(f + 10, linkCfg.rxFree()); wr16(f + 12, 0);
  f[14] = linkAck;
  f[15] = (armed ? 1 : 0) | ((armed && wifiArmOff > 0.5f) ? 0 : 2);
  uint8_t* pl = f + LINK_HDR;
  linkCfg.txPeek(pl, nc);
  linkLog.txPeek(pl + nc, nl);
  if (tl) {
    LinkTel t;
    linkTelFill(t);
    memcpy(pl + nc + nl, &t, tl);
  }
  wr16(f + LINK_FRAME - 2, linkCrc(f, LINK_HDR + nc + nl + tl));
  linkSentCfg = nc;
  linkSentLog = nl;
  linkTelSent = tl > 0;
}

// Once per control loop (and while waiting in blocking routines). Never blocks.
static void linkService() {
  if (!linkDev) return;
  const uint32_t ms = millis();
  if (linkBusy) {
    spi_transaction_t* rt = nullptr;
    if (spi_device_get_trans_result(linkDev, &rt, 0) != ESP_OK) return;   // frame still running
    linkBusy = false;
    linkDoneMs = ms;
    linkParse(ms);
    return;                                      // the next frame only after ESP32 #2 is ready again
  }
  if (!linkUp()) { linkCfg.txClear(); linkLog.txClear(); }   // nobody there: do not pile up old lines
  if (!digitalRead(PIN_LINK_RDY)) return;        // ESP32 #2 not ready (or not fitted)
  if (!linkRdyEdge && (uint32_t)(ms - linkDoneMs) <= 20) return;   // wait for the rising edge (fallback 20 ms)
  linkRdyEdge = false;
  linkBuild(ms);
  memset(&linkTr, 0, sizeof(linkTr));
  linkTr.length = LINK_FRAME * 8;
  linkTr.tx_buffer = linkTxF;
  linkTr.rx_buffer = linkRxF;
  if (spi_device_queue_trans(linkDev, &linkTr, 0) != ESP_OK) return;
  linkBusy = true;
  linkCfg.txDrop(linkSentCfg);                   // the bytes are on their way now
  linkLog.txDrop(linkSentLog);
  if (linkTelSent) linkTelMs = ms;
}

// =====================================================================
// 4b. BACKGROUND ANALYSES ON CORE 0 (since v0.40)
// =====================================================================
// On the Teensy these ran in slices inside the control loop. Here they run in their own task on core 0, so the
// control loop on core 1 keeps its timing: dynamic notch peak search (one axis every 10 ms), gyro spectrum (one of
// six every 10 ms), step response windows (every 512 ms in flight) and the step response for "stats".
static void anaTask(void*) {
  uint32_t lastDn = 0, lastSp = 0;
  for (;;) {
    if (spResetReq) { spectrumResetNow(); spResetReq = false; }
    if (srResetReq) { srResetNow(); srResetReq = false; }
    const uint32_t ms = millis();
    if ((uint32_t)(ms - lastDn) >= 10) {
      lastDn = ms;
      if (dynCount >= 0.5f) { dynNotchAnalyze(dnAxis); dnAxis = (dnAxis + 1) % 3; }
    }
    if ((uint32_t)(ms - lastSp) >= 10) { lastSp = ms; spectrumUpdate(); }
    srProcess();
    if (srStepsReq) { srStepsReq = false; srComputeSteps(); srStepsDone = true; }
    vTaskDelay(1);
  }
}

static void anaStart() {
  if (anaTaskH) return;
  if (xTaskCreatePinnedToCore(anaTask, "wovAna", 8192, nullptr, 1, &anaTaskH, 0) != pdPASS) {
    anaTaskH = nullptr;
    logAll("I,ERROR: analysis task on core 0 not started\n");
  }
#endif
}

#if !WOVFC_TEENSY
SET_LOOP_TASK_STACK_SIZE(16 * 1024);              // stack of the control loop (Arduino default: 8 KB)

#endif
void setup() {
  statsReset();
#if WOVFC_TEENSY
  pinMode(PIN_LED, OUTPUT);
  statusLed(true);
  analogReadResolution(12);                     // battery voltage: 12 bit
  analogReadAveraging(8);
#else
#if ARDUINO_USB_MODE
  Serial.setTxBufferSize(4096);                   // native USB (HW CDC): set before begin()
#endif
#endif
  Serial.begin(115200);
#if WOVFC_TEENSY
  ESP_SERIAL.addMemoryForWrite(espTxBuf, sizeof(espTxBuf));
  ESP_SERIAL.addMemoryForRead(espRxBuf, sizeof(espRxBuf));
  ESP_SERIAL.begin(ESP_BAUD);
  LOG_SERIAL.addMemoryForWrite(logTxBuf, sizeof(logTxBuf));
  LOG_SERIAL.begin(LOG_BAUD);
  GPS_SERIAL.addMemoryForRead(gpsRxBuf, sizeof(gpsRxBuf));
  GPS_SERIAL.addMemoryForWrite(gpsTxBuf, sizeof(gpsTxBuf));
#else
#if ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);                       // never wait for a USB host that does not read
#endif
  EEPROM.begin(EE_SIZE);
  statusLed(true);
  analogReadResolution(12);                       // battery voltage: 12 bit
#endif
  ports[0].io = &Serial;       ports[0].nonblock = false;
  ports[1].io = &ESP_SERIAL;   ports[1].nonblock = true;
#if !WOVFC_TEENSY
  linkBegin();                                    // SPI link to ESP32 #2 (section 3c)
#endif
  uint8_t calBoot = escCalBootTake();             // ESC calibration at this power-up? (flag is cleared at once)
  if (calBoot == 0) motorsInit();                 // ESCs get a zero signal immediately
#if WOVFC_TEENSY
  else analogWriteResolution(ANALOG_BITS);        // calibration: no signal until the protocol is known (below)

  // RTC: plausible only if it ran on (coin cell) and is well after the compile time (without a coin cell the
  // Teensy starts it with the compile time at power-up)
  rtcBootOk = (uint32_t)rtc_get() > 1704067200UL && (uint32_t)rtc_get() > buildEpoch() + 600;
  if (rtcBootOk) timeSrc = 3;
#else
  // calibration: no signal until the protocol is known (below)
#endif

  paramsDefaults();
  bool fromEeprom = paramsLoad();
  if (osdCh >= 5.5f && chanClash() && strncmp(chanClash(), "osd_ch", 6) == 0) {   // OSD switch on another switch's channel
    logAll("I,osd_ch = channel %d is already in use (%s) -> no OSD switch (osd_ch 0)\n", (int)(osdCh + 0.5f), chanClash());
    osdCh = 0.0f;
  }
  nameLoad();
  if (calBoot && !escIsDshot()) escCalHigh = true;  // motorsInit (via the hooks) then starts with the maximum pulse
  applyAllHooks();                                // set up filters, mounting matrix and receiver port from the parameters
  if (escCalHigh) escCalBootRun(calBoot);         // holds the maximum, then minimum (blocking, before the IMU)
#if !WOVFC_TEENSY
  anaStart();                                     // background analyses on core 0 (tables exist now)
#endif

  logAll("I,%s\n", FW_VERSION);
#if WOVFC_TEENSY
  if (rtcBootOk) {
    char tb[24];
    fmtTime(tb, sizeof(tb), timeNow());
    logAll("I,Time (RTC with coin cell): %s\n", tb);
  }
#else
  logAll("I,ESP32 #1 (flight control): %lu MHz, control loop on core %d, analyses on core 0, WiFi off\n",
         (unsigned long)getCpuFrequencyMhz(), (int)xPortGetCoreID());
#endif
  logAll("%s\n", fromEeprom ? "I,Parameters loaded from EEPROM" : "I,Default parameters (EEPROM empty or invalid)");
  if (fromEeprom && eeFixed > 0) logAll("I,%d parameters out of range -> default value\n", eeFixed);
  if (!mpuInit()) {
    logAll("I,ERROR: MPU6050 not found (check the wiring: SDA = " PIN_LBL "%d, SCL = " PIN_LBL "%d)\n", PIN_SDA, PIN_SCL);
    calibOK = false;
    return;
  }
  logAll("I,IMU calibration: hold the vehicle still ...\n");
  calibOK = calibrateImu();
  if (calibOK) {
    logAll("I,Start attitude: roll %.1f  pitch %.1f\n", roll_deg, pitch_deg);
    logAll("I,Ready.\n");
  } else {
    logAll("I,ERROR: IMU calibration failed\n");
  }
#if !WOVFC_TEENSY
  imuTaskStart();                                // from now on the IMU is read on core 0
#endif
}

// ---------------------------------------------------------------------
// LOOP TIME BENCH ("looptime"): measured every pass, armed or not, in windows of LOOP_HZ passes (1 s).
//   imu  = taking over the IMU sample and filtering it (the I2C read itself runs on core 0, see imuTask)
//   work = sensor, attitude, controller, mixer, outputs (same value as in "stats" and in the flight log)
//   pass = the whole pass incl. USB, LED, GPS, OSD data and link to ESP32 #2 (must stay below LOOP_US)
static uint32_t ltImuSum = 0, ltImuMax = 0, ltWorkSum = 0, ltWorkMax = 0, ltPassSum = 0, ltPassMax = 0, ltOver = 0, ltN = 0;
static uint32_t ltImuAvgR = 0, ltImuMaxR = 0, ltWorkAvgR = 0, ltWorkMaxR = 0, ltPassAvgR = 0, ltPassMaxR = 0, ltOverR = 0;
static uint32_t ltWindows = 0, ltPassMaxAll = 0;
// Time per section of the pass (same 1 s window): sum / max and the result of the last window
const int LT_SEC = 10;
static const char* const LT_NAME[LT_SEC] = {
  "1 sensor + attitude (Mahony)", "2 receiver, arming, CRSF tel.", "3 transition, Euler angles", "4 setpoints + PID",
  "5 mixer + motors + servos", "6 statistics + flight log", "7 status LED + LED strip", "8 USB/configurator",
  "9 battery, GPS, OSD", "10 Heartbeat + Link"};
static uint32_t ltSecSum[LT_SEC], ltSecMax[LT_SEC], ltSecAvgR[LT_SEC], ltSecMaxR[LT_SEC];
static uint32_t ltT = 0;
static uint32_t ltPass[LT_SEC];          // time per section in the current pass (for the overrun diagnosis)
static inline void IRAM_ATTR ltMark(int i) {
  uint32_t t = micros(), d = t - ltT;
  ltT = t;
  ltPass[i] = d;
  ltSecSum[i] += d;
  if (d > ltSecMax[i]) ltSecMax[i] = d;
}

// Overrun diagnosis (v0.41): for each pass over budget (sensor to outputs > LOOP_US) the section that took the most
// time is counted (shown by "stats"). While armed the first 10 per arming go into the flight log as an event with
// the time of every section, e.g. "Takt 1054 us: 1:820 2:95 3:40 4:60 5:39".
static void overrunNote(uint32_t workUs) {
  if (!armed) ovLogged = 0;
  if (workUs <= LOOP_US) return;
  int k = 0;
  for (int i = 1; i < 5; i++) if (ltPass[i] > ltPass[k]) k = i;
  ovSec[k]++;
  if (armed && ovLogged < 10) {
    ovLogged++;
    char b[64];
    snprintf(b, sizeof(b), "Overrun %lu us: 1:%lu 2:%lu 3:%lu 4:%lu 5:%lu", (unsigned long)workUs,
             (unsigned long)ltPass[0], (unsigned long)ltPass[1], (unsigned long)ltPass[2], (unsigned long)ltPass[3],
             (unsigned long)ltPass[4]);
    logEvent(b);
  }
}

static void IRAM_ATTR loopTimeAdd(uint32_t imuUs, uint32_t workUs, uint32_t passUs) {
  ltImuSum += imuUs;  if (imuUs > ltImuMax) ltImuMax = imuUs;
  ltWorkSum += workUs; if (workUs > ltWorkMax) ltWorkMax = workUs;
  ltPassSum += passUs; if (passUs > ltPassMax) ltPassMax = passUs;
  if (passUs > ltPassMaxAll) ltPassMaxAll = passUs;
  if (passUs > LOOP_US) ltOver++;
  if (++ltN >= LOOP_HZ) {
    ltImuAvgR = ltImuSum / ltN;  ltImuMaxR = ltImuMax;
    ltWorkAvgR = ltWorkSum / ltN; ltWorkMaxR = ltWorkMax;
    ltPassAvgR = ltPassSum / ltN; ltPassMaxR = ltPassMax;
    ltOverR = ltOver; ltWindows++;
    for (int i = 0; i < LT_SEC; i++) { ltSecAvgR[i] = ltSecSum[i] / ltN; ltSecMaxR[i] = ltSecMax[i]; ltSecSum[i] = 0; ltSecMax[i] = 0; }
    ltImuSum = ltImuMax = ltWorkSum = ltWorkMax = ltPassSum = ltPassMax = ltOver = ltN = 0;
  }
}

static void printLoopTime() {
  if (ltWindows == 0) { reply("I,looptime: no full second measured yet\n"); return; }
  reply("I,Control loop %lu Hz, budget %lu us per pass (last second, %s)\n",
        (unsigned long)LOOP_HZ, (unsigned long)LOOP_US, armed ? "armed" : "disarmed");
  if (calibOK) {
    reply("I,  IMU takeover+filters: mean %4lu us, max %4lu us\n", (unsigned long)ltImuAvgR, (unsigned long)ltImuMaxR);
    if (imuTaskOn) {
      uint32_t n = imuI2cN, sum = imuI2cSum;
      reply("I,  I2C read (core 0):      mean %4lu us, max %4lu us, samples too late: %lu\n",
            (unsigned long)(n ? sum / n : 0), (unsigned long)imuI2cMaxUs, (unsigned long)imuLate);
      imuI2cSum = 0; imuI2cN = 0; imuI2cMaxUs = 0;
    } else {
      reply("I,  I2C read:              in the control loop (included in the value above)\n");
    }
  } else
    reply("I,  IMU read (I2C):         none - no IMU, the values below are too low\n");
  reply("I,  sensor to output:       mean %4lu us, max %4lu us\n", (unsigned long)ltWorkAvgR, (unsigned long)ltWorkMaxR);
  reply("I,  whole pass:             mean %4lu us, max %4lu us, max since start %lu us\n",
        (unsigned long)ltPassAvgR, (unsigned long)ltPassMaxR, (unsigned long)ltPassMaxAll);
  reply("I,  passes above %lu us: %lu,  mean reserve: %ld %%\n", (unsigned long)LOOP_US, (unsigned long)ltOverR,
        (long)(100 - (long)(ltPassAvgR * 100 / LOOP_US)));
  reply("I,  sections (mean / max us):\n");
  for (int i = 0; i < LT_SEC; i++)
    reply("I,    %-36s %5lu / %5lu\n", LT_NAME[i], (unsigned long)ltSecAvgR[i], (unsigned long)ltSecMaxR[i]);
}

// "looptime bench": runs parts of the control loop many times in a row. Then the code is in the instruction
// cache and the time is the pure computing time. Much smaller than the same section in "looptime" means the
// control loop waits for code fetched from the flash (cache misses). Blocks about 0.1 s, disarmed only.
static void loopBench() {
  if (armed) { reply("ERR,disarmed only\n"); return; }
  float sq0 = q0, sq1 = q1, sq2 = q2, sq3 = q3;
  uint32_t t0 = micros();
  for (int i = 0; i < 100; i++) updateEuler();
  uint32_t dEuler = micros() - t0;
  volatile float vx = 0.3f;
  float acc = 0;
  t0 = micros();
  for (int i = 0; i < 1000; i++) { float x = vx + i * 1e-4f; acc += sinf(x) + cosf(x) + atan2f(x, 1.0f - x) + asinf(x); }
  uint32_t dMath = micros() - t0;
  vx = acc;
  t0 = micros();
  for (int i = 0; i < 100; i++) mahonyUpdate(0.01f, 0.02f, 0.03f, 0.0f, 0.0f, 1.0f, 0.001f);
  uint32_t dMah = micros() - t0;
  q0 = sq0; q1 = sq1; q2 = sq2; q3 = sq3;
  updateEuler();
  t0 = micros();
  for (int i = 0; i < 100; i++) { mixMotors(); motorsOutput(); servosOutput(); }
  uint32_t dOut = micros() - t0;
  t0 = micros();
  for (int i = 0; i < 1000; i++) (void)micros();
  uint32_t dMicros = micros() - t0;
  reply("I,looptime bench (code in the cache, per call):\n");
  reply("I,  updateEuler:                %6.2f us   (in the loop: section 3)\n", dEuler / 100.0f);
  reply("I,  mahonyUpdate:               %6.2f us   (in the loop: part of section 1)\n", dMah / 100.0f);
  reply("I,  mixer + motors + servos:   %6.2f us   (in the loop: section 5)\n", dOut / 100.0f);
  reply("I,  sinf+cosf+atan2f+asinf:     %6.2f us\n", dMath / 1000.0f);
  reply("I,  micros():                   %6.3f us\n", dMicros / 1000.0f);
}

void IRAM_ATTR loop() {
  static uint32_t nextTick = micros();
  static uint32_t lastUs = micros();

  // Wait for the next tick; keep reading the receiver meanwhile
  while ((int32_t)(micros() - nextTick) < 0) {
    rxUpdate();
  }
  uint32_t now = micros();
  ltT = now;
  nextTick += LOOP_US;
  if ((int32_t)(now - nextTick) > (int32_t)(4 * LOOP_US)) nextTick = now + LOOP_US;   // catch up instead of lagging behind

  float dt = (float)(now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt < 0.0002f) dt = 0.0002f;
  if (dt > 0.01f) dt = 0.01f;

  // 1) Sensor and attitude (ESP32: spectrum and step response run in a background task on core 0)
  uint32_t imuUs = 0;
  if (calibOK) {
    uint32_t tImu = micros();
    readImu();
    imuUs = micros() - tImu;
    dynNotchUpdate();                             // ESP32: takes over new notch frequencies from core 0
#if WOVFC_TEENSY
    spectrumUpdate();                             // Teensy: the analyses run in slices inside the loop
    srProcess();
#endif
    mahonyUpdate(gyroB[0] * DEG2RAD, gyroB[1] * DEG2RAD, gyroB[2] * DEG2RAD,
                 accB[0], accB[1], accB[2], dt);
  }
  ltMark(0);

  // 2) Radio and arming
  rxUpdate();
  bool link = rcLinkOk();
  updateArming(link);
  crsfTelemetryUpdate();
  ltMark(1);

  // 3) Transition fader (VTOL), then the attitude in the (possibly tilted) control frame
  updateTransition(dt);
  if (calibOK) updateEuler();
  ltMark(2);

  // 4) Controller (in forward flight it keeps working at low throttle, e.g. when gliding)
  computeSetpoints();
  if (!armed) airborne = false;
  else if (thrNorm > AIR_START_THR) airborne = true;
  bool airNow = airMode > 0.5f && airborne;
  if (airNow != airActive && armed) { logEvent(airNow ? "Air Mode active" : "Air Mode off"); evAdd(EV_AIR, airNow ? 1 : 0, 0); }
  airActive = airNow;
  bool pidActive = armed && (!lowThrottle || trPos > 0.5f || airActive);
  runRatePid(dt, pidActive && (!vtolOn || trPos < 0.98f));     // hover controller (held at zero when faded out)
  runFwPid(dt, pidActive && vtolOn && trPos > 0.02f);          // forward flight controller
  ltMark(3);

  // 5) Motors
  escCalUpdate();
  mixMotors();
  motorsOutput();
  servosOutput();
  ltMark(4);

  // 6) Flight statistics (computation time up to here = sensor, controller, mixer, output)
  uint32_t workUs = micros() - now;
  overrunNote(workUs);
  statsUpdate(dt, link, workUs);
  logUpdate(workUs);
  ltMark(5);

  // 7) Display, USB and link to ESP32 #2
  loopCount++;
  updateLed();
  ledStripUpdate();
  ltMark(6);
  serialPoll();
  streamUpdate();
  paramPump();
  mixPump();
  spectrumPump();
  reportPump();
  ltMark(7);
  batUpdate();
  gpsUpdate();
  osdUpdate();
  ltMark(8);
  espHeartbeat();
  linkService();
  ltMark(9);
  loopTimeAdd(imuUs, workUs, micros() - now);
}
