# Vario sensor board

Firmware for a diymore ESP32-S3 Mini with a BMP581, a Beitian BN-280 GPS and an SD
card. It measures, calculates, and sends finished values to the display, which is the
HaloNew project. Keep the two folders side by side: this one uses `HaloNew/shared`.

**Not yet proven in flight.** Use it alongside certified instruments, never instead.

## Wiring

| Part | Pins |
| --- | --- |
| BMP581 | SDA 8, SCL 9 |
| BN-280 | its TX to 4, its RX to 5 |
| SD card | SCK 6, MOSI 7, MISO 10, CS 11 |
| Display | 43 and 44, and GND: see the display README for the two ways to wire it |

## SD card

Put WinPilot `.plr` polars in a folder called `data`. Choose the glider with SET on the
display. With no card or no polars, an ASK 13 is used. Each flight is logged as an
unsigned `.igc` file; the log starts once the ground speed has passed 40 km/h for 3 s.

## What the numbers are

- **Vario:** rate of climb from cockpit pressure, through a Kalman filter. It has **no total energy
  compensation**: pulling up shows as lift.
- **Wind:** measured from each full circle flown, and trusted for 30 minutes.
- **IAS, TAS:** worked out from GPS speed and that wind, not measured. Shown as `--`
  until a wind is known. **Never fly by them.**
- **Speed to fly:** from the polar, MacCready, and the rise or sink of the air, allowing
  for the height and for speed gained or given up. Until a wind is known it is the still
  air speed. It takes no account of water ballast or bugs.

## Code

| File | Does |
| --- | --- |
| `src/flight.cpp` | all the calculations, with no hardware in it |
| `src/storage.cpp`, `include/files.h` | polars and flight logs |
| `src/main.cpp` | sensors, link, settings |
