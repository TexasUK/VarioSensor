// The text of the files on the SD card: polars in, flight logs out. No hardware in here.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "polar.h"

// Reads the data line of a WinPilot .plr file:
//   mass, ballast, speed1, sink1, speed2, sink2, speed3, sink3, wing area
// in km/h and m/s, with the sinks negative. False for comments and anything unusable.
inline bool plrLine(const char* line, Polar& p) {
  if (!strncmp(line, "\xEF\xBB\xBF", 3)) line += 3;
  float v[8];
  for (int i = 0; i < 8; i++) {
    char* end;
    v[i] = strtof(line, &end);
    if (end == line) return false;               // a comment, or not a number
    while (*end == ' ' || *end == '\t') end++;
    if (i < 7 && *end != ',') return false;
    line = end + 1;
  }
  for (int i = 2; i < 8; i += 2)
    if (v[i] < 30 || v[i] > 400 || v[i + 1] >= 0 || v[i + 1] < -15) return false;
  return p.fit(v[2], v[3], v[4], v[5], v[6], v[7], fmaxf(v[2], fmaxf(v[4], v[6])));
}

struct IgcPoint {
  int32_t clock;                // UTC, seconds since midnight
  double lat, lon;
  float pressureAlt, gpsAlt;    // m; the first on 1013.25 hPa
  bool valid3d;
};

// An IGC B record without its line end. Needs 36 characters.
inline void igcFix(char* out, const IgcPoint& p) {
  auto thousandths = [](double degrees) { return (long)llround(fabs(degrees) * 60000); };
  auto height = [](float h) { return isnan(h) ? 0 : h < -999 ? -999 : h > 20000 ? 20000 : (int)lroundf(h); };
  long lat = thousandths(p.lat), lon = thousandths(p.lon);
  snprintf(out, 36, "B%02d%02d%02d%02ld%05ld%c%03ld%05ld%c%c%05d%05d",
           (int)(p.clock / 3600 % 24), (int)(p.clock / 60 % 60), (int)(p.clock % 60),
           lat / 60000 % 91, lat % 60000, p.lat < 0 ? 'S' : 'N', lon / 60000 % 181, lon % 60000, p.lon < 0 ? 'W' : 'E',
           p.valid3d ? 'A' : 'V', height(p.pressureAlt), height(p.valid3d ? p.gpsAlt : 0));
}
