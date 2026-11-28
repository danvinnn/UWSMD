#include "events.h"

#include <cstdarg>

namespace Events {
namespace {

constexpr size_t CAPACITY = 32;
Entry ring[CAPACITY];
size_t head = 0;  // next write slot
size_t used = 0;
Listener listener = nullptr;

}  // namespace

void setListener(Listener l) { listener = l; }

void post(Level level, const char *code, const char *fmt, ...) {
  Entry &e = ring[head];
  e.ms = millis();
  e.level = level;
  strlcpy(e.code, code ? code : "", sizeof e.code);
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.msg, sizeof e.msg, fmt, ap);
  va_end(ap);
  head = (head + 1) % CAPACITY;
  if (used < CAPACITY) used++;

  if (level == Level::Info) Serial.println(e.msg);
  else Serial.printf("%s: %s\n", level == Level::Alarm ? "ALARM" : "WARNING", e.msg);
  if (listener) listener(e);
}

size_t count() { return used; }

const Entry &at(size_t i) { return ring[(head + CAPACITY - used + i) % CAPACITY]; }

const char *levelName(Level l) {
  switch (l) {
    case Level::Warn: return "warn";
    case Level::Alarm: return "alarm";
    default: return "info";
  }
}

}  // namespace Events
