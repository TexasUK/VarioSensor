// The SD card: glider polars, and a log of each flight. All of it runs in its own
// task, because a card can stall for a long time.
#pragma once
#include "files.h"

struct Glider { char name[32]; Polar polar; };

void storageBegin();
// The gliders found, once the card has been read; always at least one. Null until then.
const Glider* storageGliders(int& count);

struct LogDate { int year, month, day; };
void logStart(const LogDate& date, const IgcPoint& first, const char* glider);
void logPoint(const IgcPoint& p);
void logStop();
