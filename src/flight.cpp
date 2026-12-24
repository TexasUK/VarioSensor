#include "flight.h"

static constexpr float STANDARD_PA = 101325, RAD = 0.017453293f;
static constexpr float SMOOTH_S = 0.35f;                  // response time of the vario
static constexpr float WIND_GOOD_S = 30 * 60;            // how long a measured wind is trusted

float altitudeFromPressure(float pa, float seaLevelPa) {
  return 44330.77f * (1 - powf(pa / seaLevelPa, 0.190263f));
}

static float angleBetween(float a, float b) {            // from a to b, -180 to 180
  float d = fmodf(b - a, 360);
  return d > 180 ? d - 360 : d < -180 ? d + 360 : d;
}

static float bearing(float x, float y) {
  float d = atan2f(x, y) / RAD;
  return d < 0 ? d + 360 : d;
}

// ---- Wind ----

bool WindFinder::add(float vx, float vy, float turn, float dt, float& windX, float& windY, float& airspeed) {
  if (turned * turn < 0 && fabsf(turn) > 3) clear();     // turning the other way
  if (n == MAX || seconds > 90) clear();                 // too slow for a proper circle
  x[n] = vx;
  y[n++] = vy;
  turned += turn;
  seconds += dt;
  if (fabsf(turned) < 360 || n < 10) return false;

  // Least squares circle through the velocities
  double mx = 0, my = 0;
  for (int i = 0; i < n; i++) { mx += x[i]; my += y[i]; }
  mx /= n; my /= n;
  double uu = 0, vv = 0, uv = 0, uz = 0, vz = 0, zz = 0;
  for (int i = 0; i < n; i++) {
    double u = x[i] - mx, v = y[i] - my, z = u * u + v * v;
    uu += u * u; vv += v * v; uv += u * v; uz += u * z; vz += v * z; zz += z;
  }
  double det = 2 * (uu * vv - uv * uv);
  bool ok = det > 1e-3 * zz * zz;
  if (ok) {
    double cu = (uz * vv - vz * uv) / det, cv = (vz * uu - uz * uv) / det;
    double r = sqrt(cu * cu + cv * cv + zz / n), error = 0;
    for (int i = 0; i < n; i++) {
      double e = hypot(x[i] - mx - cu, y[i] - my - cv) - r;
      error += e * e;
    }
    error = sqrt(error / n);
    double wx = mx + cu, wy = my + cv;
    ok = r > 12 && r < 60 && error < 0.15 * r && hypot(wx, wy) < 40;
    if (ok) {
      windX = wx;
      windY = wy;
      airspeed = r;
    }
  }
  clear();
  return ok;
}

// ---- Pressure ----

void FlightComputer::onPressure(float pa, float dt) {
  if (!(pa > 20000 && pa < 115000)) return;
  float h = altitudeFromPressure(pa, STANDARD_PA);       // not on QNH, so changing that cannot upset the vario
  if (!started || dt > 1 || dt <= 0 || fabsf(h - height) > 100) {
    pressure = pa;
    height = h;
    climb = 0;
    started = true;
    return;
  }
  // Follows height and rate of climb together, critically damped
  float g = dt / SMOOTH_S;
  height += climb * dt;
  float miss = h - height, keep = expf(-g);
  height += (1 - keep * keep) * miss;
  climb += (1 - keep) * (1 - keep) / dt * miss;
  pressure = pa;
  average.add(climb, dt, circling);
  updateFlying(dt);
}

void FlightComputer::updateFlying(float dt) {
  if (!flying) {
    fastFor = haveFix && speed > 40 ? fastFor + dt : 0;
    if (fastFor < 3) return;
    flying = true;
    flightSeconds = fastFor;
    stillFor = 0;
    return;
  }
  flightSeconds += dt;
  // Hovering in wave also has no ground speed, so height must be steady for a while too
  bool still = haveFix && speed < 15 && fabsf(climb) < 0.3f;
  stillFor = still ? stillFor + dt : 0;
  if (stillFor < 60) return;
  flying = circling = false;
  fastFor = turnFor = 0;
}

// ---- GPS ----

void FlightComputer::onGps(const GpsFix& fix, float dt) {
  bool first = !haveFix || dt <= 0 || dt > 3;
  haveFix = true;
  speed = fix.speed;
  clock = fix.clock;
  windAge += dt > 0 ? dt : 0;
  if (windAge > WIND_GOOD_S) haveWind = false;
  if (isnan(fix.track) || isnan(track) || first) {
    track = fix.track;
    turnRate = 0;
    finder.clear();
    updateAirspeed(first ? 0 : dt);
    return;
  }
  updateTurn(fix.track, dt);
  updateAirspeed(dt);
}

void FlightComputer::updateTurn(float newTrack, float dt) {
  float turn = angleBetween(track, newTrack);
  track = newTrack;
  turnRate += (turn / dt - turnRate) * (1 - expf(-dt / 4));

  // A steady turn one way for a while is circling; a brief one is not
  bool other = fabsf(turnRate) > 6;
  if (circling) other = fabsf(turnRate) < 4;
  turnFor = other && flying ? turnFor + dt : 0;
  if (turnFor > (circling ? 4 : 8)) {
    circling = !circling;
    turnFor = 0;
  }

  if (!flying || fabsf(turnRate) < 3) {
    finder.clear();
    return;
  }
  float v = speed / 3.6f, wx, wy, air;
  if (!finder.add(v * sinf(track * RAD), v * cosf(track * RAD), turn, dt, wx, wy, air)) return;
  float k = haveWind ? 0.4f : 1;                         // later circles refine the first
  windX += (wx - windX) * k;
  windY += (wy - windY) * k;
  windAge = 0;
  haveWind = true;
}

void FlightComputer::updateAirspeed(float dt) {
  if (!flying || !haveWind || isnan(track) || isnan(height)) {
    tas = ias = NAN;
    airUp = 0;
    return;
  }
  float v = speed / 3.6f, x = v * sinf(track * RAD) - windX, y = v * cosf(track * RAD) - windY;
  float now = hypotf(x, y) * 3.6f;
  tas = isnan(tas) ? now : tas + (now - tas) * (1 - expf(-dt / 1.5f));
  float density = pressure / STANDARD_PA * 288.15f / (288.15f - 0.0065f * height);
  ias = tas * sqrtf(density);
  if (!(polar.a > 0) || circling) airUp = 0;
  else airUp += (climb + polar.sink(fmaxf(ias, polar.vMin)) - airUp) * (1 - expf(-dt / 6));
}

void FlightComputer::onGpsLost() {
  haveFix = false;
  speed = track = tas = ias = NAN;
  turnRate = airUp = turnFor = 0;
  clock = -1;
  circling = false;
  finder.clear();
}

// ---- Results ----

FlightData FlightComputer::data() const {
  FlightData d;
  if (started) {
    d.vario = climb;
    d.average = average.mean();
    d.altitude = altitudeFromPressure(101325 * powf(1 - height / 44330.77f, 1 / 0.190263f), qnhPa);
  }
  d.ias = ias;
  d.tas = tas;
  d.speedToFly = polar.speedToFly(macCready, airUp);
  d.track = track;
  if (haveWind) {
    d.windFrom = bearing(-windX, -windY);
    d.windSpeed = hypotf(windX, windY) * 3.6f;
  }
  d.clock = clock;
  d.flightTime = flying ? (int32_t)flightSeconds : -1;
  d.gpsFix = haveFix;
  d.circling = circling;
  return d;
}
