// Vario sensor board: reads the BMP581 and the BN-280, works out the flight, sends it
// to the display 20 times a second, and logs flights to the SD card. It needs nothing
// from the display to get going, so a restart in flight has the vario back at once.
#include <Arduino.h>
#include <Adafruit_BMP5xx.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
#include "flight.h"
#include "link.h"
#include "pins.h"
#include "storage.h"

static constexpr uint32_t SEND_MS = 50, GLIDER_MS = 1000, SAVE_MS = 5000, REPORT_MS = 5000;
static constexpr uint32_t GPS_OLD_MS = 2500, PRESSURE_OLD_MS = 1000;

struct PressureSample { float pa; uint32_t us; };

static QueueHandle_t samples;
static TinyGPSPlus gps;
static FlightComputer computer;
static Preferences prefs;
static int gliderIndex = -1, qnh = 1013;
static uint32_t pressureMs = 0, gpsBytes = 0, linkBytes = 0, linkGood = 0;
static float macCready = 1;

// ---- Pressure ----

static bool startSensor(Adafruit_BMP5xx& bmp) {
  if (!bmp.begin(BMP5XX_ALTERNATIVE_ADDRESS, &Wire) && !bmp.begin(BMP5XX_DEFAULT_ADDRESS, &Wire)) return false;
  return bmp.setPressureOversampling(BMP5XX_OVERSAMPLING_16X) && bmp.setTemperatureOversampling(BMP5XX_OVERSAMPLING_2X) &&
         bmp.setIIRFilterCoeff(BMP5XX_IIR_FILTER_COEFF_1) && bmp.setOutputDataRate(BMP5XX_ODR_50_HZ) &&
         bmp.setPowerMode(BMP5XX_POWERMODE_NORMAL);
}

// What drives a line: a powered sensor board holds it high through its own resistor.
static const char* lineState(int pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delay(1);
  bool withDown = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);
  delay(1);
  bool withUp = digitalRead(pin);
  return withDown ? "high, as it should be" : withUp ? "not connected" : "held low";
}

// If this board restarts during a reading, the sensor can be left waiting to finish it,
// holding SDA low. Clocking it on by hand lets it finish. Leaves the bus started.
static void freeBus() {
  Wire.end();
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 18 && !digitalRead(I2C_SDA_PIN); i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  digitalWrite(I2C_SCL_PIN, LOW);                // and a stop, to end it properly
  pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(10);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
}

static void reportWiring() {
  Wire.end();
  const char *sda = lineState(I2C_SDA_PIN), *scl = lineState(I2C_SCL_PIN);
  freeBus();
  Serial.printf("BMP581 not found. SDA %s; SCL %s; I2C devices:", sda, scl);
  int found = 0;
  for (uint8_t a = 8; a < 120; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission()) continue;
    Serial.printf(" 0x%02X", a);
    found++;
  }
  Serial.println(found ? "" : " none");
}

// Runs on its own so that nothing else can delay a reading. Starts the sensor again if it stops.
static void pressureTask(void*) {
  static Adafruit_BMP5xx bmp;
  for (;;) {
    freeBus();
    while (!startSensor(bmp)) {
      reportWiring();
      vTaskDelay(pdMS_TO_TICKS(2000));
    }
    Serial.println("BMP581 started");
    float last = 0;
    uint32_t newMs = millis();
    TickType_t wake = xTaskGetTickCount();
    while (millis() - newMs < 1000) {
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
      if (!bmp.performReading() || bmp.pressure == last) continue;      // the same one again
      last = bmp.pressure;
      newMs = millis();
      PressureSample s = { last * 100, micros() };
      xQueueSend(samples, &s, 0);
    }
  }
}

static void readPressure(uint32_t now) {
  static uint32_t lastUs = 0;
  PressureSample s;
  while (xQueueReceive(samples, &s, 0)) {
    computer.onPressure(s.pa, (s.us - lastUs) / 1e6f);
    lastUs = s.us;
    pressureMs = now;
  }
}

// ---- GPS ----

static void sendUbx(uint8_t cls, uint8_t id, const uint8_t* body, uint8_t n) {
  uint8_t head[6] = { 0xB5, 0x62, cls, id, n, 0 }, a = 0, b = 0;
  auto sum = [&](uint8_t v) { a += v; b += a; };
  for (int i = 2; i < 6; i++) sum(head[i]);
  for (int i = 0; i < n; i++) sum(body[i]);
  uint8_t tail[2] = { a, b };
  Serial2.write(head, 6);
  Serial2.write(body, n);
  Serial2.write(tail, 2);
}

// Asks for five fixes a second, for an aircraft, and only the two messages used, which
// is what 9600 baud has room for. The GPS may forget this, so it is repeated.
static void setUpGps() {
  for (uint8_t id : { 1, 2, 3, 5 }) {            // GLL, GSA, GSV, VTG
    const uint8_t off[] = { 0xF0, id, 0 };
    sendUbx(0x06, 0x01, off, sizeof off);
  }
  const uint8_t rate[] = { 200, 0, 1, 0, 1, 0 };
  sendUbx(0x06, 0x08, rate, sizeof rate);
  uint8_t nav[36] = { 1, 0, 6 };                 // only the "airborne, under 1 g" model
  sendUbx(0x06, 0x24, nav, sizeof nav);
}

static IgcPoint point() {
  IgcPoint p;
  p.clock = gps.time.hour() * 3600 + gps.time.minute() * 60 + gps.time.second();
  p.lat = gps.location.lat();
  p.lon = gps.location.lng();
  p.pressureAlt = computer.pressureAltitude();
  p.gpsAlt = gps.altitude.meters();
  p.valid3d = gps.altitude.isValid() && gps.altitude.age() < GPS_OLD_MS;
  return p;
}

static void updateLog(const char* glider) {
  static bool logging = false;
  static int32_t second = -1;
  if (logging && !computer.isFlying()) {
    logStop();
    logging = false;
    return;
  }
  if (!computer.isFlying() || !gps.date.isValid() || gps.date.year() < 2024) return;
  IgcPoint p = point();
  if (!logging) logStart({ gps.date.year(), gps.date.month(), gps.date.day() }, p, glider);
  else if (p.clock != second) logPoint(p);
  logging = true;
  second = p.clock;
}

static void readGps(uint32_t now, const char* glider) {
  static uint32_t fixMs = 0, setUpMs = 0;
  static bool lost = true;
  while (Serial2.available()) {
    gps.encode(Serial2.read());
    gpsBytes++;
  }
  if (gpsBytes && (!setUpMs || now - setUpMs > 60000)) {
    setUpMs = now;
    setUpGps();
  }
  // Speed comes with the position, in the RMC message
  if (gps.speed.isUpdated() && gps.location.isValid() && gps.location.age() < 500) {
    GpsFix f;
    f.speed = gps.speed.kmph();                  // also marks it as read
    if (f.speed > 5 && gps.course.isValid() && gps.course.age() < 500) f.track = gps.course.deg();
    if (gps.time.isValid()) f.clock = gps.time.hour() * 3600 + gps.time.minute() * 60 + gps.time.second();
    computer.onGps(f, lost ? 0 : (now - fixMs) / 1000.0f);
    fixMs = now;
    lost = false;
    updateLog(glider);
  }
  if (!lost && now - fixMs > GPS_OLD_MS) {
    computer.onGpsLost();
    lost = true;
  }
}

// ---- Link and settings ----

static void useGlider(const Glider* list, int index) {
  gliderIndex = index;
  computer.setPolar(list[index].polar);
  Serial.printf("Glider: %s\n", list[index].name);
}

static void readLink(uint32_t now, const Glider* list, int count) {
  static LineReader reader;
  static int savedQnh = qnh;
  static uint32_t qnhMs = 0;
  while (Serial1.available()) {
    linkBytes++;
    char* line = reader.put(Serial1.read());
    LinkSettings s;
    if (!line || !linkReadSettings(line, s)) continue;
    linkGood++;
    macCready = s.macCready;
    computer.setMacCready(macCready);
    if (s.qnh != qnh) {
      qnh = s.qnh;
      qnhMs = now;
      computer.setQnh(qnh);
    }
    if (list && s.glider >= 0 && s.glider < count && s.glider != gliderIndex) {
      useGlider(list, s.glider);
      prefs.putString("glider", list[gliderIndex].name);     // by name: the card may change
    }
  }
  if (qnh != savedQnh && now - qnhMs > SAVE_MS) {
    prefs.putInt("qnh", qnh);
    savedQnh = qnh;
  }
}

static void writeLink(uint32_t now, const Glider* list, int count) {
  static uint32_t sentMs = 0, gliderMs = 0;
  char line[LINK_LINE];
  if (now - sentMs >= SEND_MS) {
    sentMs = now;
    FlightData d = computer.data();
    if (now - pressureMs > PRESSURE_OLD_MS) d.vario = d.average = d.altitude = NAN;
    Serial1.write((const uint8_t*)line, linkWriteFlight(line, sizeof line, d));
  }
  if (list && now - gliderMs >= GLIDER_MS) {
    gliderMs = now;
    Serial1.write((const uint8_t*)line, linkWriteGlider(line, sizeof line, gliderIndex, count, list[gliderIndex].name));
  }
}

// The display's line rests high. Checked without disturbing the port, by swapping its pull-up.
static const char* linkLineState() {
  gpio_num_t pin = (gpio_num_t)LINK_RX_PIN;
  int high = 0;
  gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
  delayMicroseconds(50);
  for (int i = 0; i < 20; i++) {
    high += gpio_get_level(pin);
    delayMicroseconds(20);
  }
  gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
  return high ? "connected" : "not connected, or held low";
}

static void report(uint32_t now) {
  static uint32_t lastMs = 0;
  if (now - lastMs < REPORT_MS) return;
  lastMs = now;
  FlightData d = computer.data();
  Serial.printf("alt %.1f m, vario %.2f m/s, GPS %s (%u bytes, %u good messages, %u bad), %u satellites, %.0f km/h, %s%s\n", d.altitude, d.vario,
                d.gpsFix ? "ok" : gpsBytes ? "no fix" : "silent", (unsigned)gpsBytes, (unsigned)gps.passedChecksum(),
                (unsigned)gps.failedChecksum(), (unsigned)gps.satellites.value(), gps.speed.kmph(),
                computer.isFlying() ? "flying" : "on the ground", d.circling ? ", circling" : "");
  Serial.printf("from the display: %u bytes, %u good messages, line %s; MC %.2f m/s, QNH %d, speed to fly %.0f km/h\n",
                (unsigned)linkBytes, (unsigned)linkGood, linkLineState(), macCready, qnh, d.speedToFly);
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(1);                      // not 0: that waits for ever if a PC is there but not reading
  Serial1.setTxBufferSize(512);
  Serial1.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  prefs.begin("sensor");
  qnh = prefs.getInt("qnh", qnh);
  computer.setQnh(qnh);
  samples = xQueueCreate(50, sizeof(PressureSample));
  xTaskCreatePinnedToCore(pressureTask, "pressure", 4096, nullptr, 5, nullptr, 1);
  storageBegin();
}

void loop() {
  uint32_t now = millis();
  int count = 0;
  const Glider* list = storageGliders(count);
  if (list && gliderIndex < 0) {
    String wanted = prefs.getString("glider", "");
    int found = 0;
    for (int i = 0; i < count; i++)
      if (wanted == list[i].name) found = i;
    useGlider(list, found);
  }
  readPressure(now);
  readGps(now, list ? list[gliderIndex].name : "");
  readLink(now, list, count);
  writeLink(now, list, count);
  report(now);
  delay(2);
}
