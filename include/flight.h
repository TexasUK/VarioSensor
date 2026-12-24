// Everything worked out from the pressure and GPS readings. No hardware in here,
// so that it can be tested on a PC.
#pragma once
#include "flight_data.h"
#include "polar.h"

float altitudeFromPressure(float pa, float seaLevelPa);      // m, standard atmosphere

struct GpsFix {
  float speed = NAN;            // km/h over the ground
  float track = NAN;            // degrees true; NAN when too slow to tell
  int32_t clock = -1;           // UTC, seconds since midnight
};

// Finds the wind from the way the ground speed changes round a full circle: the
// velocities lie on a circle of their own, as wide as the airspeed and centred on the wind.
class WindFinder {
  static constexpr int MAX = 300;
  float x[MAX], y[MAX];
  int n = 0;
  float turned = 0, seconds = 0;

 public:
  void clear() { n = 0; turned = seconds = 0; }
  // velocity east and north in m/s; turn in degrees since the last one. True once a wind is found.
  bool add(float vx, float vy, float turn, float dt, float& windX, float& windY, float& airspeed);
};

// A Kalman filter for height and rate of climb, from noisy heights alone.
class ClimbFilter {
  float hh = 0, hv = 0, vv = 0;                              // how unsure it is of both, and together

 public:
  float height = NAN, climb = 0;                             // m, m/s
  void start(float h);
  void add(float h, float dt);
};

class FlightComputer {
 public:
  void setPolar(const Polar& p) { polar = p; }
  void setMacCready(float ms) { macCready = ms; }
  void setQnh(int hPa) { qnhPa = hPa * 100.0f; }
  void onPressure(float pa, float dt);
  void onGps(const GpsFix& fix, float dt);
  void onGpsLost();
  FlightData data() const;
  bool isFlying() const { return flying; }
  float pressureAltitude() const { return baro.height; }          // m, on 1013.25 hPa

 private:
  Polar polar;
  float macCready = 1, qnhPa = 101325;
  // Pressure
  bool started = false;
  float pressure = NAN;                                      // Pa
  ClimbFilter baro;
  Averager average;
  // GPS
  bool haveFix = false;
  float speed = NAN, track = NAN, turnRate = 0;              // km/h, degrees, degrees/s
  int32_t clock = -1;
  // Flight
  bool flying = false, circling = false;
  float fastFor = 0, stillFor = 0, turnFor = 0, flightSeconds = 0;
  // Wind and airspeed
  WindFinder finder;
  bool haveWind = false;
  float windX = 0, windY = 0, windAge = 0;                   // m/s, blowing towards; s
  float tas = NAN, ias = NAN, airUp = 0;                     // km/h, km/h, m/s
  float speedHeight = NAN;                                   // m, the height the airspeed is worth

  void updateFlying(float dt);
  void updateTurn(float newTrack, float dt);
  void updateAirspeed(float dt);
  float thinAir() const;
};
