# NEO-6M GPS module for Wokwi

A Wokwi custom chip that emulates a NEO-6M GPS module, like the common
GY-NEO6MV2 board. It sends NMEA sentences over UART at 9600 baud once a second
and pulses PPS on each second while it has a fix. It also accepts the usual UBX
and `$PUBX` configuration messages.

GPS libraries such as TinyGPSPlus work with it unchanged. Sliders set where the
receiver is and how it moves: position, altitude, speed and heading. Other
sliders set how many satellites it uses, whether it can see the sky, and how
much the position wanders.

## Use it in a Wokwi project

Add the chip to the `dependencies` in your project's `diagram.json`:

```json
"dependencies": {
  "chip-neo6m": "github:DarwinWasWrong/wokwi-neo6m-chip@1.0.0"
}
```

Then add a part of type `chip-neo6m` and wire its TX to a serial RX pin. For the
example, add `TinyGPSPlus` in the Library Manager. A complete example (Arduino
Uno, TinyGPSPlus on SoftwareSerial, PPS counter) is in [`example/`](example).

## Pins

| Pin | Use |
| --- | --- |
| TX | GPS serial out: connect to the board's RX (pin 4 in the example) |
| RX | GPS serial in: connect to the board's TX (pin 3 in the example) |
| PPS | 100 ms high pulse at each whole second, only while there is a fix |
| VCC, GND | not checked |

## Sliders

| Control | Range | Default | Effect |
| --- | --- | --- | --- |
| Latitude | -89 to 89 | 51.4779 | starting latitude (+ north) |
| Longitude | -180 to 180 | -0.0015 | starting longitude (+ east) |
| Altitude (m) | -100 to 9000 | 45 | height above sea level |
| Speed (km/h) | 0–300 | 0 | ground speed |
| Heading (deg) | 0–359 | 0 | direction of travel, 0 = north, 90 = east |
| Satellites used | 0–12 | 8 | 3 gives a 2D fix, 4 or more a 3D fix, fewer than 3 no fix |
| Sky view | 0–1 | 1 | 0 = blocked (no fix), 1 = clear |
| Position noise (m rms) | 0–20 | 0 | slow random wander of the reported position |

- With a speed set, the position moves along the heading. Moving the latitude or
  longitude slider jumps to the new place.
- The default position is the Royal Observatory, Greenwich. Set your own with
  `"attrs": { "lat": "40.7128", "lon": "-74.0060" }` on the part.

## Attributes (set in diagram.json)

| Attribute | Default | Effect |
| --- | --- | --- |
| `baud` | 9600 | UART speed |
| `ttff` | 3 | seconds from power-up (or a cold start) to the first fix |
| `year`, `month`, `day` | 2026, 1, 1 | UTC date at power-up |
| `hour`, `minute`, `second` | 12, 0, 0 | UTC time at power-up |

The chip can't read a real clock, so UTC time counts from these values in
simulation time.

## What it sends

- **At power-up:** after 0.5 s, the `$GPTXT` start-up banner.
- **Each epoch (once a second by default),** in the NEO-6's order:
  - `$GPRMC`: time, status, position, speed (knots), course, date.
  - `$GPVTG`: course, speed in knots and km/h.
  - `$GPGGA`: time, position, fix quality, satellites, HDOP, altitude.
  - `$GPGSA`: 2D/3D fix, satellites used, PDOP, HDOP and VDOP.
  - `$GPGSV`: satellites in view (the ones used plus 3 weak ones), with
    elevation, azimuth and signal strength.
  - `$GPGLL`: position, time, status.
  - `$GPZDA`: date and time. Off by default; turn it on with CFG-MSG or PUBX,40.
- **Before the first fix:** the sentences go out with empty fields, the way a
  real receiver sends them.
- **After the first fix:** the time stays valid even if the fix is lost.
- **Fix quality:** HDOP goes down as more satellites are used (1.05 with 8,
  1.80 with 3).

## What it accepts

UBX messages (with checksums) and `$PUBX` NMEA messages:

| Message | Effect |
| --- | --- |
| CFG-RATE (06 08) | measurement period, 100 ms or more; poll gives the current one |
| CFG-MSG (06 01) | rate of any NMEA sentence above, or of NAV-POSLLH, NAV-STATUS, NAV-VELNED or NAV-TIMEUTC; poll gives the rate |
| CFG-PRT (06 00) | poll gives the port settings; a baud change is refused (NAK): set the `baud` attribute instead |
| CFG-RST (06 04) | hot, warm or cold start; a hardware reset also restores the default messages and rate |
| CFG-CFG and other CFG | acknowledged, no effect |
| NAV-POSLLH, NAV-STATUS, NAV-VELNED, NAV-TIMEUTC | poll (empty message) gives one now |
| MON-VER (0A 04) | poll gives the version: "7.03 (45969)", hardware 00040007 |
| `$PUBX,40,<msg>,..` | sets the UART1 rate of an NMEA sentence, e.g. `$PUBX,40,GSV,0,0,0,0,0,0*59` turns GSV off |

CFG messages get ACK-ACK or ACK-NAK, as on the real module.

## Display

A small picture of the module, with the PPS LED blinking on each pulse. Below it:
- the fix ("3D FIX", "2D FIX", "SEARCH" or "NO FIX") and the satellites used
- latitude and longitude
- altitude, speed and heading
- UTC time and date

## Tips

- On an Uno, SoftwareSerial blocks interrupts while it receives, which slows
  `Serial.print`. Printing a long line in the middle of a GPS burst can overflow
  SoftwareSerial's 64-byte buffer and lose characters, which then show as
  failed checksums. The example prints in the quiet gap after each burst. The
  same thing happens with a real module.
- SoftwareSerial can't receive while it transmits, so replies to commands can be
  lost if you send several commands back to back. Wait about 100 ms between
  commands, or use a board with a spare hardware serial port.

## Example output

```
NEO-6M GPS with TinyGPSPlus
No fix  PPS 0  chars 197  bad 0
2000-00-00 00:00:00  No fix  PPS 0  chars 538  bad 0
2000-00-00 00:00:00  No fix  PPS 0  chars 879  bad 0
2026-01-01 12:00:03  Lat 51.477901  Lon -0.001500  Alt 45.0 m  Sats 8  HDOP 1.05  0.0 km/h  Course 0.0  PPS 0  chars 1375  bad 0
2026-01-01 12:00:04  Lat 51.477901  Lon -0.001500  Alt 45.0 m  Sats 8  HDOP 1.05  0.0 km/h  Course 0.0  PPS 1  chars 1871  bad 0
```

## Tested

Tested in Wokwi with an Arduino Uno and TinyGPSPlus:

- The banner arrives, then sentences with no fix, then a 3D fix at 3 s. All
  checksums are valid and TinyGPSPlus counts no failures.
- At the defaults it reads 51.477901, -0.001500, 45.0 m, 8 satellites and
  HDOP 1.05, with a PPS pulse each second and the PPS LED lit for about 10% of
  the time (61 blinks in about a minute).
- At 36 km/h heading 90, longitude grows 0.000144° a second, which is 10 m at
  this latitude.
- 3 satellites give a 2D fix with HDOP 1.80.
- With the sky blocked there is no fix, PPS stops and the time keeps running.
  The fix returns 1 s after the sky clears.
- UBX and PUBX checks:
  - MON-VER poll answered.
  - GSV off (CFG-MSG) and GLL off (PUBX,40) work.
  - CFG-RATE 500 ms gives two epochs a second.
  - NAV-POSLLH poll gives lat 514779015 and hMSL 45000 mm.
  - NAV-STATUS every 2 epochs shows a 3D fix and TTFF 3000 ms.
  - A CFG-PRT baud change gets a NAK.

## Credits

Written by Claude (Anthropic's AI model, using Claude Code), working with
Darwin WasWrong. Co-author: AnonEngineering.

AnonEngineering spotted that the PPS LED never lit, and Google's Gemini wrote the
fix.

## License

MIT
