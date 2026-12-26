# Vario sensor board: notes for Claude

One half of a two-board glider vario. The decisions, state of play and next steps for both
halves are in `../HaloNew/CLAUDE.md`: read that first. If it is missing, clone
https://github.com/TexasUK/HaloNew beside this folder. This project does not build without it.

This repository is public, so put nothing private in it. `backup/` is ignored on purpose: it is
the board's old firmware with its saved settings. Never commit it.

- `src/flight.cpp` has no hardware in it, so that it can be tested on a PC. Keep it that way,
  and run `bash tools/tests/run.sh` after changing it.
- `tools/read_sensor.py` shows what the board reports: sensors, GPS, link, and wiring faults.
- The vario comes from pressure alone, through a Kalman filter. GPS gives circling, wind and an
  estimated airspeed, and corrects only the speed to fly for speed gained or given up. Correcting
  the needle as well made it noisy, and removed only about half of the false climb.
- The filter was tuned with assumed sensor noise. The real noise has been measured
  and is lower, but keep the settings until it has been flown: see `../HaloNew/CLAUDE.md`.
- It replaces https://github.com/TexasUK/ESP32S3_Vario_SensorBoard. The wiring is the same, but
  do not copy its calculations: flight detection was inverted and the turn rate was always zero.
