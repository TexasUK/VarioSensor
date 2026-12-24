#include "storage.h"
#include <Arduino.h>
#include <SPI.h>
#include <SdFat.h>
#include <algorithm>
#include <atomic>
#include <vector>
#include "pins.h"

static constexpr size_t MAX_GLIDERS = 500;
static constexpr uint32_t SYNC_MS = 10000;       // the most that a power cut can lose

struct LogEvent {
  enum Kind : uint8_t { Start, Point, Stop } kind;
  LogDate date;
  IgcPoint point;
  char glider[32];
};

static SdFs sd;
static std::vector<Glider> gliders;
static std::atomic<bool> glidersReady { false };
static QueueHandle_t events;

static bool readPolar(FsFile& file, Polar& p) {
  char line[200];
  int n;
  while ((n = file.fgets(line, sizeof line)) > 0)
    if (plrLine(line, p)) return true;
  return false;
}

static void readGliders(bool card) {
  FsFile dir, file;
  if (card && dir.open("/data") && dir.isDirectory()) {
    while (gliders.size() < MAX_GLIDERS && file.openNext(&dir, O_RDONLY)) {
      char name[64];
      size_t n = file.getName(name, sizeof name);
      if (!file.isDirectory() && n > 4 && name[0] != '.' && !strcasecmp(name + n - 4, ".plr")) {
        Glider g;
        name[n - 4] = 0;
        snprintf(g.name, sizeof g.name, "%.31s", name);
        if (readPolar(file, g.polar)) gliders.push_back(g);
        else Serial.printf("No usable polar in %s.plr\n", name);
      }
      file.close();
    }
    std::sort(gliders.begin(), gliders.end(), [](const Glider& a, const Glider& b) { return strcasecmp(a.name, b.name) < 0; });
  }
  Serial.printf("%u gliders read from the card\n", gliders.size());
  if (gliders.empty()) {
    Glider g = { "ASK 13", {} };
    g.polar.fit(78.05f, -0.79f, 124.03f, -1.97f, 170.0f, -4.54f, 170);
    gliders.push_back(g);
  }
  glidersReady = true;
}

static bool openLog(FsFile& f, const LogEvent& e) {
  char name[32];
  int32_t t = e.point.clock;
  snprintf(name, sizeof name, "/%04d%02d%02d_%02d%02d%02d.igc", e.date.year, e.date.month, e.date.day,
           (int)(t / 3600), (int)(t / 60 % 60), (int)(t % 60));
  if (!f.open(name, O_WRONLY | O_CREAT | O_TRUNC)) {
    Serial.printf("Could not create %s\n", name);
    return false;
  }
  f.print("AXXXVARIO\r\n");                      // XXX: not from an approved maker
  f.printf("HFDTEDATE:%02d%02d%02d,01\r\n", e.date.day, e.date.month, e.date.year % 100);
  f.printf("HFPLTPILOTINCHARGE:\r\nHFGTYGLIDERTYPE:%s\r\nHFGIDGLIDERID:\r\n", e.glider);
  f.print("HFDTMGPSDATUM:WGS84\r\nHFFTYFRTYPE:Vario sensor board\r\nHFGPSRECEIVER:Beitian,BN-280\r\n"
          "HFPRSPRESSALTSENSOR:Bosch,BMP581\r\nHFALGALTGPS:GEO\r\nHFALPALTPRESSURE:ISA\r\n");
  Serial.printf("Logging to %s\n", name);
  return true;
}

static void storageTask(void*) {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  bool card = sd.begin(SdSpiConfig(SD_CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(16)));
  if (!card) Serial.println("No SD card: flights will not be logged");
  readGliders(card);

  FsFile log;
  uint32_t syncMs = 0;
  LogEvent e;
  for (;;) {
    xQueueReceive(events, &e, portMAX_DELAY);
    if (!card) continue;
    if (e.kind == LogEvent::Start) {
      if (log.isOpen()) log.close();
      openLog(log, e);
      syncMs = millis();
    }
    if (!log.isOpen()) continue;
    if (e.kind == LogEvent::Stop) {
      log.close();
      Serial.println("Log closed");
      continue;
    }
    char line[36];
    igcFix(line, e.point);
    log.print(line);
    log.print("\r\n");
    if (millis() - syncMs < SYNC_MS) continue;
    syncMs = millis();
    if (!log.sync()) Serial.println("Could not write to the card");
  }
}

static void post(LogEvent::Kind kind, const LogDate& date, const IgcPoint& point, const char* glider) {
  LogEvent e;
  e.kind = kind;
  e.date = date;
  e.point = point;
  snprintf(e.glider, sizeof e.glider, "%s", glider);
  if (xQueueSend(events, &e, 0) != pdTRUE) Serial.println("The card is too slow: a log point was lost");
}

void storageBegin() {
  events = xQueueCreate(30, sizeof(LogEvent));
  xTaskCreatePinnedToCore(storageTask, "storage", 8192, nullptr, 1, nullptr, 0);
}

const Glider* storageGliders(int& count) {
  if (!glidersReady) return nullptr;
  count = gliders.size();
  return gliders.data();
}

void logStart(const LogDate& date, const IgcPoint& first, const char* glider) {
  post(LogEvent::Start, date, first, glider);
}

void logPoint(const IgcPoint& p) { post(LogEvent::Point, LogDate(), p, ""); }
void logStop() { post(LogEvent::Stop, LogDate(), IgcPoint(), ""); }
